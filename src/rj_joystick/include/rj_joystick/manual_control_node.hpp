#pragma once

#include <functional>
#include <memory>
#include <unordered_map>

#include <SDL2/SDL.h>
#include <fmt/format.h>
#include <rclcpp/rclcpp.hpp>
#include <spdlog/spdlog.h>

#include <rj_common/context.hpp>
#include <rj_common/node.hpp>
#include <rj_control_msgs/msg/manipulator_setpoint.hpp>
#include <rj_control_msgs/msg/motion_setpoint.hpp>
#include <rj_geometry/ssl_robot_constants.hpp>
#include <rj_geometry/util.hpp>
#include <rj_joystick_msgs/srv/list_joysticks.hpp>
#include <rj_joystick_msgs/srv/set_manual.hpp>
#include <rj_ros_common/topic_names.hpp>

#include "rj_joystick/manual_control.hpp"
#include "rj_joystick/sdl_manual_control.hpp"

namespace joystick {

/**
 * Keeps track of joysticks (and other manual control methods) and assigning them to robots.
 *
 * Services:
 *  - ListJoysticks: get a list of joysticks and robots to which they are assigned
 *  - SetManual: assign a particular robot to a joystick and remove the robot previously assigned to
 * that joystick, if any
 *
 * Publishes on manipulator and motion setpoints, only for the robots being controlled.
 */
class ManualControlNode : public rclcpp::Node {
public:
    ManualControlNode();

private:
    void stop_robot(int robot_id);
    void publish(int robot_id, const ControllerCommand& command);

    void set_manual(const std::string& uuid, std::optional<int> robot_id);
    void remove_controller(ManualController* controller);
    std::shared_ptr<ManualControlParams> params_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

    std::vector<std::unique_ptr<ManualControllerProvider>> providers_;
    std::map<ManualController*, std::optional<int>> controllers_;

    rclcpp::Service<rj_joystick_msgs::srv::ListJoysticks>::SharedPtr list_joysticks_;
    rclcpp::Service<rj_joystick_msgs::srv::SetManual>::SharedPtr set_manual_;

    std::vector<rclcpp::Publisher<rj_control_msgs::msg::MotionSetpoint>::SharedPtr>
        motion_setpoint_pubs_;
    std::vector<rclcpp::Publisher<rj_control_msgs::msg::ManipulatorSetpoint>::SharedPtr>
        manipulator_setpoint_pubs_;

    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace joystick

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    auto manual = std::make_shared<joystick::ManualControlNode>();
    rclcpp::spin(manual);
    rclcpp::shutdown();
    return 0;
}