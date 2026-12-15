#pragma once

#include <rclcpp/type_adapter.hpp>

#include <rj_common/time.hpp>
#include <rj_control_msgs/msg/manipulator_setpoint.hpp>
#include <rj_control_msgs/msg/motion_setpoint.hpp>
#include <rj_geometry_msgs/msg/point.hpp>
#include <rj_radio_msgs/msg/robot_status.hpp>
#include <rj_ui_msgs/msg/robot_placement.hpp>

#include "rj_radio/network_radio/robot_control_message.hpp"
#include "rj_radio/network_radio/robot_status_message.hpp"
#include "rj_radio/robot_hardware_params.hpp"

namespace radio {

struct NetworkRadioCommand {
    int robot_id;
    std::shared_ptr<rj_control_msgs::msg::MotionSetpoint> motion_setpoint;
    std::shared_ptr<rj_control_msgs::msg::ManipulatorSetpoint> manipulator_setpoint;
    const radio::RobotHardwareParams& hardware_params;
};

}  // namespace radio

namespace rclcpp {

template <>
struct TypeAdapter<radio::RobotControlMessage, radio::NetworkRadioCommand> {
    using is_specialized = std::true_type;
    using custom_type = radio::RobotControlMessage;
    using ros_message_type = radio::NetworkRadioCommand;

    static void convert_to_ros_message(const custom_type& source, ros_message_type& destination) {
        destination.robot_id = source.robot_id;
        destination.motion_setpoint = std::make_shared<rj_control_msgs::msg::MotionSetpoint>();
        destination.motion_setpoint->velocity_x_mps =
            static_cast<float>(source.body_x) / radio::RobotControlMessage::VELOCITY_SCALE_FACTOR;
        destination.motion_setpoint->velocity_y_mps =
            static_cast<float>(source.body_y) / radio::RobotControlMessage::VELOCITY_SCALE_FACTOR;
        destination.motion_setpoint->velocity_z_radps =
            static_cast<float>(source.body_w) / radio::RobotControlMessage::VELOCITY_SCALE_FACTOR;

        destination.manipulator_setpoint =
            std::make_shared<rj_control_msgs::msg::ManipulatorSetpoint>();
        destination.manipulator_setpoint->dribbler_speed = source.dribbler_speed;
        destination.manipulator_setpoint->shoot_mode = source.shoot_mode;
        destination.manipulator_setpoint->kick_speed = source.kick_strength;
    }

    static void convert_to_custom(const ros_message_type& source, custom_type& destination) {
        destination.robot_id = source.robot_id;
        if (source.motion_setpoint) {
            destination.body_x =
                static_cast<int16_t>(source.motion_setpoint->velocity_x_mps *
                                     radio::RobotControlMessage::VELOCITY_SCALE_FACTOR);
            destination.body_y =
                static_cast<int16_t>(source.motion_setpoint->velocity_y_mps *
                                     radio::RobotControlMessage::VELOCITY_SCALE_FACTOR);
            destination.body_w =
                static_cast<int16_t>(source.motion_setpoint->velocity_z_radps *
                                     radio::RobotControlMessage::VELOCITY_SCALE_FACTOR);
        } else {
            destination.body_x = 0;
            destination.body_y = 0;
            destination.body_w = 0;
        }

        if (source.manipulator_setpoint) {
            destination.dribbler_speed = source.manipulator_setpoint->dribbler_speed;
            destination.shoot_mode = source.manipulator_setpoint->shoot_mode;
            destination.kick_strength = source.manipulator_setpoint->kick_speed;
        } else {
            destination.dribbler_speed = 0;
            destination.shoot_mode = 0;
            destination.kick_strength = 0;
        }
    }
};

template <>
struct TypeAdapter<radio::RobotStatusMessage, rj_radio_msgs::msg::RobotStatus> {
    using is_specialized = std::true_type;
    using custom_type = radio::RobotStatusMessage;
    using ros_message_type = rj_radio_msgs::msg::RobotStatus;

    static void convert_to_ros_message(const custom_type& source, ros_message_type& destination) {
        destination.robot_id = source.robot_id;
        destination.battery_voltage = source.battery_voltage;
    }

    static void convert_to_custom(const ros_message_type& source, custom_type& destination) {
        destination.robot_id = source.robot_id;
        destination.battery_voltage = source.battery_voltage;
    }
};

}  // namespace rclcpp