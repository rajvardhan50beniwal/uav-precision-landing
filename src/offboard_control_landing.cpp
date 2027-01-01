/**
 * @file offboard_control_landing.cpp
 * @brief Closed-loop PX4 offboard control node:
 *        pre-stream & gated arm/offboard -> takeoff -> 4-corner NED square
 *        waypoint mission -> gated landing -> auto-disarm completion.
 *
 * Frame conventions:
 * - PX4 uXRCE-DDS topics use the local NED world frame (x: North, y: East,
 *   z: Down — negative z is altitude above origin) and FRD body frame
 *   (Forward-Right-Down).
 * - ROS 2 / Gazebo standard is ENU world (East-North-Up) and FLU body
 *   (Forward-Left-Up). This node talks directly to PX4 over /fmu/in/ and
 *   /fmu/out/ topics, so all position setpoints and VehicleLocalPosition
 *   feedback are strictly in PX4 local NED coordinates.
 *
 * Verified PX4 v1.16.2 / px4_msgs (release/1.16) DDS topics:
 * - Pub: /fmu/in/offboard_control_mode   (MESSAGE_VERSION = 0)
 * - Pub: /fmu/in/trajectory_setpoint     (MESSAGE_VERSION = 0)
 * - Pub: /fmu/in/vehicle_command         (MESSAGE_VERSION = 0)
 * - Sub: /fmu/out/vehicle_status_v1      (MESSAGE_VERSION = 1)
 * - Sub: /fmu/out/vehicle_local_position (MESSAGE_VERSION = 0)
 */

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

using namespace std::chrono_literals;
using namespace px4_msgs::msg;

namespace {

constexpr double kControlRateHz = 20.0;
constexpr uint64_t kPrestreamTicks = 20;         // 1.0 s at 20 Hz
constexpr uint64_t kCmdRetryIntervalTicks = 20;  // ~1 Hz command retry
constexpr float kTargetYawRad = -3.14159265f / 2.0f;

}  // namespace

enum class FlightState {
    INIT,
    TAKEOFF,
    WAYPOINT,
    LAND,
    DONE,
    ABORT
};

// 2D (x, y) waypoint in PX4 local NED meters; z is fixed at target_z_.
struct Waypoint {
    float x;
    float y;
};

class OffboardControlLanding : public rclcpp::Node {
public:
    OffboardControlLanding() : Node("offboard_control_landing") {
        this->declare_parameter<double>("takeoff_altitude_m", 5.0);
        this->declare_parameter<double>("hover_duration_sec", 5.0);
        this->declare_parameter<double>("wp_acceptance_radius_m", 0.35);
        this->declare_parameter<double>("init_timeout_sec", 15.0);
        this->declare_parameter<double>("phase_timeout_sec", 30.0);
        this->declare_parameter<double>("land_timeout_sec", 60.0);

        const double takeoff_altitude_m =
            this->get_parameter("takeoff_altitude_m").as_double();
        const double hover_duration_sec =
            this->get_parameter("hover_duration_sec").as_double();
        wp_acceptance_radius_m_ = static_cast<float>(
            this->get_parameter("wp_acceptance_radius_m").as_double());
        const double init_timeout_sec =
            this->get_parameter("init_timeout_sec").as_double();
        const double phase_timeout_sec =
            this->get_parameter("phase_timeout_sec").as_double();
        const double land_timeout_sec =
            this->get_parameter("land_timeout_sec").as_double();

        target_z_ = -static_cast<float>(takeoff_altitude_m);
        hold_ticks_ = static_cast<uint64_t>(
            std::llround(hover_duration_sec * kControlRateHz));
        init_timeout_ticks_ = static_cast<uint64_t>(
            std::llround(init_timeout_sec * kControlRateHz));
        phase_timeout_ticks_ = static_cast<uint64_t>(
            std::llround(phase_timeout_sec * kControlRateHz));
        land_timeout_ticks_ = static_cast<uint64_t>(
            std::llround(land_timeout_sec * kControlRateHz));

        // 4-corner NED square visited after TAKEOFF finishes hovering at (0, 0, target_z_).
        waypoints_ = {
            {5.0f, 0.0f},
            {5.0f, 5.0f},
            {0.0f, 5.0f},
            {0.0f, 0.0f}  // return above origin before landing
        };

        RCLCPP_INFO(
            this->get_logger(),
            "Configured: altitude=%.1fm (NED z=%.1fm), hold=%.1fs, "
            "accept_radius=%.2fm, %zu waypoints",
            takeoff_altitude_m, target_z_, hover_duration_sec,
            wp_acceptance_radius_m_, waypoints_.size());

        offboard_control_mode_pub_ =
            this->create_publisher<OffboardControlMode>(
                "/fmu/in/offboard_control_mode", 10);
        trajectory_setpoint_pub_ =
            this->create_publisher<TrajectorySetpoint>(
                "/fmu/in/trajectory_setpoint", 10);
        vehicle_command_pub_ =
            this->create_publisher<VehicleCommand>(
                "/fmu/in/vehicle_command", 10);

        vehicle_status_sub_ = this->create_subscription<VehicleStatus>(
            "/fmu/out/vehicle_status_v1", rclcpp::SensorDataQoS(),
            [this](const VehicleStatus::UniquePtr msg) {
                status_received_ = true;
                if (msg->nav_state != last_nav_state_) {
                    RCLCPP_INFO(this->get_logger(),
                                "nav_state changed: %u -> %u",
                                last_nav_state_, msg->nav_state);
                    last_nav_state_ = msg->nav_state;
                }
                if (msg->arming_state != last_arming_state_) {
                    RCLCPP_INFO(this->get_logger(),
                                "arming_state changed: %u -> %u",
                                last_arming_state_, msg->arming_state);
                    last_arming_state_ = msg->arming_state;
                }
                nav_state_ = msg->nav_state;
                arming_state_ = msg->arming_state;
            });

        local_pos_sub_ = this->create_subscription<VehicleLocalPosition>(
            "/fmu/out/vehicle_local_position", rclcpp::SensorDataQoS(),
            [this](const VehicleLocalPosition::UniquePtr msg) {
                local_pos_valid_ = msg->xy_valid && msg->z_valid;
                pos_x_ = msg->x;
                pos_y_ = msg->y;
                pos_z_ = msg->z;
            });

        timer_ = this->create_wall_timer(
            50ms, std::bind(&OffboardControlLanding::timer_callback, this));

        RCLCPP_INFO(this->get_logger(), "Offboard control node started");
    }

private:
    rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_control_mode_pub_;
    rclcpp::Publisher<TrajectorySetpoint>::SharedPtr trajectory_setpoint_pub_;
    rclcpp::Publisher<VehicleCommand>::SharedPtr vehicle_command_pub_;
    rclcpp::Subscription<VehicleStatus>::SharedPtr vehicle_status_sub_;
    rclcpp::Subscription<VehicleLocalPosition>::SharedPtr local_pos_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    bool status_received_ = false;
    uint8_t nav_state_ = 0;
    uint8_t arming_state_ = 0;
    uint8_t last_nav_state_ = 255;     // sentinel so first value always logs
    uint8_t last_arming_state_ = 255;  // sentinel so first value always logs

    bool local_pos_valid_ = false;
    float pos_x_ = 0.0f;
    float pos_y_ = 0.0f;
    float pos_z_ = 0.0f;

    float target_z_ = -5.0f;
    float wp_acceptance_radius_m_ = 0.35f;
    uint64_t hold_ticks_ = 100;
    uint64_t init_timeout_ticks_ = 300;
    uint64_t phase_timeout_ticks_ = 600;
    uint64_t land_timeout_ticks_ = 1200;

    std::vector<Waypoint> waypoints_;
    size_t current_wp_index_ = 0;

    FlightState state_ = FlightState::INIT;
    uint64_t state_ticks_ = 0;
    uint64_t settle_ticks_ = 0;
    uint64_t ticks_since_last_cmd_ = kCmdRetryIntervalTicks;
    bool land_confirmed_ = false;

    float distance_3d(float tx, float ty, float tz) const {
        const float dx = pos_x_ - tx;
        const float dy = pos_y_ - ty;
        const float dz = pos_z_ - tz;
        return std::sqrt(dx * dx + dy * dy + dz * dz);
    }

    void enter_land(const char *reason) {
        RCLCPP_INFO(this->get_logger(), "Entering LAND: %s", reason);
        state_ = FlightState::LAND;
        state_ticks_ = 0;
        settle_ticks_ = 0;
        ticks_since_last_cmd_ = kCmdRetryIntervalTicks;
        land_confirmed_ = false;
    }

    void timer_callback() {
        switch (state_) {
        case FlightState::INIT:
            publish_offboard_control_mode();
            publish_trajectory_setpoint(0.0f, 0.0f, 0.0f);
            state_ticks_++;

            if (state_ticks_ >= init_timeout_ticks_) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "INIT timed out after %.1fs (status_rx=%d, local_pos_valid=%d, "
                    "nav_state=%u, arming_state=%u); aborting mission.",
                    static_cast<double>(state_ticks_) / kControlRateHz,
                    static_cast<int>(status_received_),
                    static_cast<int>(local_pos_valid_),
                    nav_state_, arming_state_);
                state_ = FlightState::ABORT;
                break;
            }

            if (state_ticks_ < kPrestreamTicks || !status_received_ ||
                !local_pos_valid_) {
                break;
            }

            if (nav_state_ == VehicleStatus::NAVIGATION_STATE_OFFBOARD &&
                arming_state_ == VehicleStatus::ARMING_STATE_ARMED) {
                RCLCPP_INFO(
                    this->get_logger(),
                    "Offboard + Armed confirmed; climbing to (0.0, 0.0, %.1f)",
                    target_z_);
                state_ = FlightState::TAKEOFF;
                state_ticks_ = 0;
                settle_ticks_ = 0;
                break;
            }

            if (ticks_since_last_cmd_ >= kCmdRetryIntervalTicks) {
                if (nav_state_ != VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
                    publish_vehicle_command(
                        VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
                    RCLCPP_INFO(this->get_logger(),
                                "Requested Offboard mode");
                }
                if (arming_state_ != VehicleStatus::ARMING_STATE_ARMED) {
                    arm();
                }
                ticks_since_last_cmd_ = 0;
            } else {
                ticks_since_last_cmd_++;
            }
            break;

        case FlightState::TAKEOFF: {
            publish_offboard_control_mode();
            publish_trajectory_setpoint(0.0f, 0.0f, target_z_);
            state_ticks_++;

            const float err = distance_3d(0.0f, 0.0f, target_z_);
            if (local_pos_valid_ && err <= wp_acceptance_radius_m_) {
                settle_ticks_++;
            } else {
                settle_ticks_ = 0;
            }

            if (settle_ticks_ >= hold_ticks_) {
                RCLCPP_INFO(
                    this->get_logger(),
                    "Takeoff altitude reached and held (err=%.2fm); "
                    "beginning waypoint navigation",
                    err);
                state_ = FlightState::WAYPOINT;
                current_wp_index_ = 0;
                state_ticks_ = 0;
                settle_ticks_ = 0;
            } else if (state_ticks_ >= phase_timeout_ticks_) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "TAKEOFF timed out after %.1fs (pos=[%.2f, %.2f, %.2f], "
                    "err=%.2fm); triggering landing failsafe",
                    static_cast<double>(state_ticks_) / kControlRateHz,
                    pos_x_, pos_y_, pos_z_, err);
                enter_land("takeoff timeout failsafe");
            }
            break;
        }

        case FlightState::WAYPOINT: {
            if (current_wp_index_ >= waypoints_.size()) {
                enter_land("no waypoints remaining");
                break;
            }

            const Waypoint &wp = waypoints_[current_wp_index_];
            publish_offboard_control_mode();
            publish_trajectory_setpoint(wp.x, wp.y, target_z_);
            state_ticks_++;

            const float err = distance_3d(wp.x, wp.y, target_z_);
            if (local_pos_valid_ && err <= wp_acceptance_radius_m_) {
                settle_ticks_++;
            } else {
                settle_ticks_ = 0;
            }

            if (settle_ticks_ >= hold_ticks_) {
                RCLCPP_INFO(
                    this->get_logger(),
                    "Reached waypoint %zu/%zu (x=%.1f, y=%.1f, z=%.1f, err=%.2fm)",
                    current_wp_index_ + 1, waypoints_.size(),
                    wp.x, wp.y, target_z_, err);
                current_wp_index_++;
                state_ticks_ = 0;
                settle_ticks_ = 0;

                if (current_wp_index_ >= waypoints_.size()) {
                    enter_land("all waypoints reached");
                }
            } else if (state_ticks_ >= phase_timeout_ticks_) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "Waypoint %zu/%zu timed out after %.1fs "
                    "(target=[%.1f, %.1f, %.1f], err=%.2fm); "
                    "triggering landing failsafe",
                    current_wp_index_ + 1, waypoints_.size(),
                    static_cast<double>(state_ticks_) / kControlRateHz,
                    wp.x, wp.y, target_z_, err);
                enter_land("waypoint timeout failsafe");
            }
            break;
        }

        case FlightState::LAND:
            state_ticks_++;

            if (arming_state_ == VehicleStatus::ARMING_STATE_DISARMED) {
                RCLCPP_INFO(this->get_logger(),
                            "Vehicle disarmed; mission complete");
                state_ = FlightState::DONE;
                break;
            }

            if (nav_state_ == VehicleStatus::NAVIGATION_STATE_AUTO_LAND) {
                if (!land_confirmed_) {
                    RCLCPP_INFO(
                        this->get_logger(),
                        "AUTO_LAND confirmed; stopped OffboardControlMode "
                        "stream, awaiting auto-disarm");
                    land_confirmed_ = true;
                }
            } else {
                // Keep offboard heartbeat only until PX4 confirms AUTO_LAND,
                // then stop streaming cleanly.
                if (nav_state_ == VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
                    publish_offboard_control_mode();
                    publish_trajectory_setpoint(pos_x_, pos_y_, target_z_);
                }
                if (ticks_since_last_cmd_ >= kCmdRetryIntervalTicks) {
                    publish_vehicle_command(
                        VehicleCommand::VEHICLE_CMD_NAV_LAND);
                    RCLCPP_INFO(this->get_logger(),
                                "Sent VEHICLE_CMD_NAV_LAND");
                    ticks_since_last_cmd_ = 0;
                } else {
                    ticks_since_last_cmd_++;
                }
            }

            if (state_ticks_ >= land_timeout_ticks_) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "LAND timed out after %.1fs without disarm "
                    "(nav_state=%u, arming_state=%u); stopping commands",
                    static_cast<double>(state_ticks_) / kControlRateHz,
                    nav_state_, arming_state_);
                state_ = FlightState::ABORT;
            }
            break;

        case FlightState::DONE:
        case FlightState::ABORT:
            break;
        }
    }

    void arm() {
        publish_vehicle_command(
            VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f);
        RCLCPP_INFO(this->get_logger(), "Arm command sent");
    }

    void publish_offboard_control_mode() {
        OffboardControlMode msg{};
        msg.position = true;
        msg.velocity = false;
        msg.acceleration = false;
        msg.attitude = false;
        msg.body_rate = false;
        msg.thrust_and_torque = false;
        msg.direct_actuator = false;
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        offboard_control_mode_pub_->publish(msg);
    }

    void publish_trajectory_setpoint(float x, float y, float z) {
        constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
        TrajectorySetpoint msg{};
        msg.position = {x, y, z};
        msg.velocity = {kNaN, kNaN, kNaN};
        msg.acceleration = {kNaN, kNaN, kNaN};
        msg.jerk = {kNaN, kNaN, kNaN};
        msg.yaw = kTargetYawRad;
        msg.yawspeed = kNaN;
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        trajectory_setpoint_pub_->publish(msg);
    }

    void publish_vehicle_command(uint32_t command, float param1 = 0.0f,
                                 float param2 = 0.0f) {
        VehicleCommand msg{};
        msg.param1 = param1;
        msg.param2 = param2;
        msg.command = command;
        msg.target_system = 1;
        msg.target_component = 1;
        msg.source_system = 1;
        msg.source_component = 1;
        msg.from_external = true;
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        vehicle_command_pub_->publish(msg);
    }
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OffboardControlLanding>());
    rclcpp::shutdown();
    return 0;
}
