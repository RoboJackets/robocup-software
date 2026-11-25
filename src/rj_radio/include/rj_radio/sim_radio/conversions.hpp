#pragma once

#include <rclcpp/type_adapter.hpp>

#include <rj_common/time.hpp>
#include <rj_control_msgs/msg/manipulator_setpoint.hpp>
#include <rj_control_msgs/msg/motion_setpoint.hpp>
#include <rj_geometry_msgs/msg/point.hpp>
#include <rj_protos/ssl_simulation_control.pb.h>
#include <rj_protos/ssl_simulation_robot_control.pb.h>
#include <rj_protos/ssl_simulation_robot_feedback.pb.h>
#include <rj_radio_msgs/msg/robot_status.hpp>
#include <rj_ui_msgs/msg/robot_placement.hpp>
#include <rj_ui_msgs/srv/sim_placement.hpp>

#include "rj_radio/robot_hardware_params.hpp"

namespace radio {

struct SimRadioCommand {
    int robot_id;
    std::shared_ptr<rj_control_msgs::msg::MotionSetpoint> motion_setpoint;
    std::shared_ptr<rj_control_msgs::msg::ManipulatorSetpoint> manipulator_setpoint;
    const radio::RobotHardwareParams& hardware_params;
};

}  // namespace radio

namespace rclcpp {

template <>
struct TypeAdapter<SimulatorCommand, rj_ui_msgs::srv::SimPlacement::Request> {
    using is_specialized = std::true_type;
    using custom_type = SimulatorCommand;
    using ros_message_type = rj_ui_msgs::srv::SimPlacement::Request;

    static void convert_to_ros_message(const custom_type& source, ros_message_type& destination) {
        if (source.has_control()) {
            const auto& control = source.control();
            if (control.has_teleport_ball()) {
                const auto& ball = control.teleport_ball();
                rj_geometry_msgs::msg::Point position;
                position.x = ball.x();
                position.y = ball.y();
                destination.ball.position.push_back(position);

                rj_geometry_msgs::msg::Point velocity;
                velocity.x = ball.vx();
                velocity.y = ball.vy();
                destination.ball.velocity.push_back(velocity);
            }

            for (const auto& robot : control.teleport_robot()) {
                rj_ui_msgs::msg::RobotPlacement robot_msg;
                robot_msg.robot_id = robot.id().id();
                robot_msg.is_blue_team = robot.id().team() == Team::BLUE;
                robot_msg.pose.position.x = robot.x();
                robot_msg.pose.position.y = robot.y();
                robot_msg.pose.heading = robot.orientation();

                destination.robots.push_back(robot_msg);
            }
        }
    }

    static void convert_to_custom(const ros_message_type& source, custom_type& destination) {
        auto* control = destination.mutable_control();
        if (!source.ball.position.empty()) {
            const auto& position = source.ball.position.at(0);
            control->mutable_teleport_ball()->set_x(static_cast<float>(position.x));
            control->mutable_teleport_ball()->set_y(static_cast<float>(position.y));
            control->mutable_teleport_ball()->set_z(0);
            control->mutable_teleport_ball()->set_vx(0);
            control->mutable_teleport_ball()->set_vy(0);
            control->mutable_teleport_ball()->set_vz(0);
            control->mutable_teleport_ball()->set_teleport_safely(true);
        }

        if (!source.ball.velocity.empty()) {
            const auto& velocity = source.ball.velocity.at(0);
            control->mutable_teleport_ball()->set_vx(velocity.x);
            control->mutable_teleport_ball()->set_vy(velocity.y);
            control->mutable_teleport_ball()->set_vz(0);
        }

        for (const auto& robot : source.robots) {
            auto* robot_proto = control->add_teleport_robot();
            robot_proto->set_x(static_cast<float>(robot.pose.position.x));
            robot_proto->set_y(static_cast<float>(robot.pose.position.y));
            robot_proto->set_orientation(static_cast<float>(robot.pose.heading));

            robot_proto->set_v_x(0);
            robot_proto->set_v_y(0);
            robot_proto->set_v_angular(0);
            robot_proto->mutable_id()->set_id(robot.robot_id);
            robot_proto->mutable_id()->set_team(robot.is_blue_team ? Team::BLUE : Team::YELLOW);
        }
    }
};

template <>
struct TypeAdapter<RobotFeedback, rj_radio_msgs::msg::RobotStatus> {
    using is_specialized = std::true_type;
    using custom_type = RobotFeedback;
    using ros_message_type = rj_radio_msgs::msg::RobotStatus;

    static void convert_to_ros_message(const custom_type& source, ros_message_type& destination) {
        destination.robot_id = source.id();
        // Fake battery voltage for sim
        destination.battery_voltage = 20.0;
        destination.motor_errors = {false, false, false, false, false};
        destination.has_ball_sense = source.dribbler_ball_contact();
        // The kicker is always charged and healthy in sim
        destination.kicker_charged = true;
        destination.kicker_healthy = true;
        destination.fpga_error = false;
    }

    static void convert_to_custom(const ros_message_type& source, custom_type& destination) {
        destination.set_id(source.robot_id);
        destination.set_dribbler_ball_contact(source.has_ball_sense);
    }
};

template <>
struct TypeAdapter<RobotControl, radio::SimRadioCommand> {
    using is_specialized = std::true_type;
    using custom_type = RobotControl;
    using ros_message_type = radio::SimRadioCommand;

    static void convert_to_ros_message(const custom_type& source, ros_message_type& destination) {
        if (source.robot_commands_size() == 0) {
            return;
        }

        destination.robot_id = source.robot_commands(0).id();
        if (source.robot_commands(0).kick_speed() > 0) {
            destination.manipulator_setpoint =
                std::make_shared<rj_control_msgs::msg::ManipulatorSetpoint>();
            if (source.robot_commands(0).kick_angle() == 0) {
                destination.manipulator_setpoint->shoot_mode =
                    rj_control_msgs::msg::ManipulatorSetpoint::SHOOT_MODE_KICK;
            } else {
                destination.manipulator_setpoint->shoot_mode =
                    rj_control_msgs::msg::ManipulatorSetpoint::SHOOT_MODE_CHIP;
            }
            destination.manipulator_setpoint->kick_speed = source.robot_commands(0).kick_speed();
        } else {
            destination.manipulator_setpoint =
                std::make_shared<rj_control_msgs::msg::ManipulatorSetpoint>();
            destination.manipulator_setpoint->shoot_mode =
                rj_control_msgs::msg::ManipulatorSetpoint::TRIGGER_MODE_STAND_DOWN;
            destination.manipulator_setpoint->kick_speed = 0;
        }
        destination.manipulator_setpoint->dribbler_speed =
            source.robot_commands(0).dribbler_speed() /
            destination.hardware_params.max_dribbler_speed * 255.0;

        if (source.robot_commands(0).has_move_command()) {
            destination.motion_setpoint = std::make_shared<rj_control_msgs::msg::MotionSetpoint>();
            destination.motion_setpoint->velocity_x_mps =
                -source.robot_commands(0).move_command().local_velocity().left();
            destination.motion_setpoint->velocity_y_mps =
                source.robot_commands(0).move_command().local_velocity().forward();
            destination.motion_setpoint->velocity_z_radps =
                source.robot_commands(0).move_command().local_velocity().angular();
        } else {
            destination.motion_setpoint = std::make_shared<rj_control_msgs::msg::MotionSetpoint>();
            destination.motion_setpoint->velocity_x_mps = 0;
            destination.motion_setpoint->velocity_y_mps = 0;
            destination.motion_setpoint->velocity_z_radps = 0;
        }
    }

    static void convert_to_custom(const ros_message_type& source, custom_type& destination) {
        RobotCommand* sim_robot = destination.add_robot_commands();
        if (!sim_robot) {
            return;
        }

        sim_robot->set_id(source.robot_id);

        // Manipulator Setpoint
        if (source.manipulator_setpoint->trigger_mode ==
            rj_control_msgs::msg::ManipulatorSetpoint::TRIGGER_MODE_STAND_DOWN) {
            sim_robot->set_kick_speed(0);
            sim_robot->set_kick_angle(0);
        } else {
            if (source.manipulator_setpoint->shoot_mode ==
                rj_control_msgs::msg::ManipulatorSetpoint::SHOOT_MODE_KICK) {
                // Flat kick
                float speed = source.manipulator_setpoint->kick_speed;
                sim_robot->set_kick_speed(speed);
                sim_robot->set_kick_angle(0);
            } else {
                // Chip kick
                float speed = source.manipulator_setpoint->kick_speed;
                sim_robot->set_kick_speed(speed);
                sim_robot->set_kick_angle(static_cast<float>(source.hardware_params.chip_angle));
            }
        }
        sim_robot->set_dribbler_speed(
            static_cast<float>(source.hardware_params.max_dribbler_speed *
                               source.manipulator_setpoint->dribbler_speed));

        // Motion Setpoint
        auto* command = sim_robot->mutable_move_command()->mutable_local_velocity();
        command->set_forward(static_cast<float>(source.motion_setpoint->velocity_y_mps));
        command->set_left(-static_cast<float>(source.motion_setpoint->velocity_x_mps));
        command->set_angular(static_cast<float>(source.motion_setpoint->velocity_z_radps));
    }
};

}  // namespace rclcpp