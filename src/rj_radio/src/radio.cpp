#include "rj_radio/radio.hpp"

#include <rj_common/ros_params.hpp>

namespace radio {

Radio::Radio() : Node{"radio"} {
    param_timeout_ = declare_required_param<double>(
        *this, "timeout", "Seconds without an update before a robot is treated as disconnected");
    hardware_params_.min_chip_speed = declare_required_param<double>(
        *this, "robot.min_chip_speed", "Chip speed (m/s) that maps to the weakest chip");
    hardware_params_.max_chip_speed = declare_required_param<double>(
        *this, "robot.max_chip_speed", "Chip speed (m/s) that maps to the strongest chip");
    hardware_params_.chip_angle =
        declare_required_param<double>(*this, "robot.chip_angle", "Simulator chip angle (degrees)");
    hardware_params_.max_dribbler_speed = declare_required_param<double>(
        *this, "robot.max_dribbler_speed", "Simulator dribbler speed at full dribble (rpm)");
    double hz = declare_required_param<double>(
        *this, "hz", "Frequency (Hz) at which to send control messages to the robots");
    tick_period_ = std::chrono::milliseconds(static_cast<int>(1000.0 / hz));

    hardware_params_callback_handle_ =
        add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& params) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;

            RobotHardwareParams updated = hardware_params_;
            for (const auto& param : params) {
                const auto& name = param.get_name();
                if (name == "robot.min_chip_speed") {
                    updated.min_chip_speed = param.as_double();
                } else if (name == "robot.max_chip_speed") {
                    updated.max_chip_speed = param.as_double();
                } else if (name == "robot.chip_angle") {
                    updated.chip_angle = param.as_double();
                } else if (name == "robot.max_dribbler_speed") {
                    updated.max_dribbler_speed = param.as_double();
                } else if (name == "hz") {
                    tick_period_ =
                        std::chrono::milliseconds(static_cast<int>(1000.0 / param.as_double()));
                    try {
                        tick_timer_->cancel();
                    } catch (const std::exception& e) {
                        RCLCPP_ERROR(get_logger(), "Failed to cancel tick timer: %s", e.what());
                    }
                    tick_timer_ = create_wall_timer(tick_period_, [this]() { tick(); });
                }
            }

            if (updated.min_chip_speed < 0 || updated.max_chip_speed <= updated.min_chip_speed ||
                updated.max_dribbler_speed < 0) {
                result.successful = false;
                result.reason =
                    "chip speeds must be nonnegative with max greater than min, and max "
                    "dribbler speed must be nonnegative";
                return result;
            }

            hardware_params_ = updated;
            return result;
        });

    timeout_callback_handle_ =
        add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& params) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;

            for (const auto& param : params) {
                if (param.get_name() == "timeout" && !(param.as_double() >= 0.0)) {
                    result.successful = false;
                    result.reason = "timeout must be nonnegative";
                    return result;
                }
            }

            for (const auto& param : params) {
                if (param.get_name() == "timeout") {
                    param_timeout_ = param.as_double();
                }
            }

            return result;
        });

    team_color_sub_ = create_subscription<rj_referee_msgs::msg::TeamColor>(
        referee::topics::kTeamColorTopic, rclcpp::QoS(1).transient_local(),
        [this](rj_referee_msgs::msg::TeamColor::SharedPtr color) {  // NOLINT
            if (color->is_blue != blue_team_) {
                switch_team(color->is_blue);
                blue_team_ = color->is_blue;
            }
        });

    for (size_t i = 0; i < kNumShells; i++) {
        robot_status_pubs_.at(i) = create_publisher<rj_radio_msgs::msg::RobotStatus>(
            topics::robot_status_topic(i), rclcpp::QoS(1));
        manipulator_subs_.at(i) = create_subscription<rj_control_msgs::msg::ManipulatorSetpoint>(
            control::topics::manipulator_setpoint_topic(i), rclcpp::QoS(1),
            [this, i](rj_control_msgs::msg::ManipulatorSetpoint::SharedPtr manipulator) {  // NOLINT
                robot_control_messages_.at(i).manipulator_setpoint = manipulator;
            });
        motion_subs_.at(i) = create_subscription<rj_control_msgs::msg::MotionSetpoint>(
            control::topics::motion_setpoint_topic(i), rclcpp::QoS(1),
            [this, i](rj_control_msgs::msg::MotionSetpoint::SharedPtr motion) {  // NOLINT
                last_updates_.at(i) = RJ::now();
                robot_control_messages_.at(i).motion_setpoint = motion;
            });
    }

    alive_robots_pub_ = create_publisher<rj_radio_msgs::msg::AliveRobots>(topics::kAliveRobotsTopic,
                                                                          rclcpp::QoS(1));

    tick_timer_ = create_wall_timer(tick_period_, [this]() { tick(); });
}

void Radio::publish_robot_status(int robot_id,
                                 const rj_radio_msgs::msg::RobotStatus& robot_status) {
    robot_status_pubs_.at(robot_id)->publish(robot_status);
}

void Radio::publish_alive_robots(const rj_radio_msgs::msg::AliveRobots& alive_robots) {
    alive_robots_pub_->publish(alive_robots);
}

bool Radio::blue_team() const { return blue_team_; }

void Radio::tick() {
    // Check for incoming messages
    poll_receive();

    // Send stop commands to robots that have not been updated in a while
    RJ::Time update_time = RJ::now();
    for (size_t i = 0; i < kNumShells; i++) {
        // If we are past the timeout
        if (last_updates_.at(i) + RJ::Seconds(param_timeout_) < update_time) {
            // Send Alive Robots an Empty Motion Command (i.e. `STOP`)
            using rj_control_msgs::msg::ManipulatorSetpoint;
            using rj_control_msgs::msg::MotionSetpoint;

            // Send a NOP packet if we haven't got any updates.
            robot_control_messages_.at(i).motion_setpoint =
                std::make_shared<MotionSetpoint>(rj_control_msgs::build<MotionSetpoint>()
                                                     .velocity_x_mps(0)
                                                     .velocity_y_mps(0)
                                                     .velocity_z_radps(0));
            robot_control_messages_.at(i).manipulator_setpoint =
                std::make_shared<ManipulatorSetpoint>(
                    rj_control_msgs::build<ManipulatorSetpoint>()
                        .shoot_mode(ManipulatorSetpoint::SHOOT_MODE_KICK)
                        .trigger_mode(ManipulatorSetpoint::TRIGGER_MODE_STAND_DOWN)
                        .kick_speed(0)
                        .dribbler_speed(0));
        }
    }

    // Send the control messages to each robot.
    send_control_messages(robot_control_messages_);
}

}  // namespace radio
