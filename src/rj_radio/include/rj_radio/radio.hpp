#pragma once

#include <rclcpp/rclcpp.hpp>
#include <spdlog/spdlog.h>

#include <rj_common/robot_intent.hpp>
#include <rj_common/strategy/positions.hpp>
#include <rj_common/topic_names.hpp>
#include <rj_control_msgs/msg/manipulator_setpoint.hpp>
#include <rj_control_msgs/msg/motion_setpoint.hpp>
#include <rj_radio_msgs/msg/alive_robots.hpp>
#include <rj_radio_msgs/msg/robot_status.hpp>
#include <rj_referee_msgs/msg/team_color.hpp>

#include "rj_radio/robot_hardware_params.hpp"

namespace radio {

/**
 * @brief The data to be sent to an individual robot
 *
 */
struct ControlMessage {
    // The motion setpoint for the robot (i.e. it's command velocity)
    std::shared_ptr<rj_control_msgs::msg::MotionSetpoint> motion_setpoint;
    // The manipulator commands for the robot (i.e. dribbler speed, kick speed, kick mode)
    std::shared_ptr<rj_control_msgs::msg::ManipulatorSetpoint> manipulator_setpoint;
};

/**
 * @brief Sends and receives information to/from our robots.
 *
 * @details This is the abstract superclass for NetworkRadio and SimRadio, which do
 * the actual work - this just declares the interface and handles sending stop commands when no new
 * commands come in for a while.
 *
 * The radio should handle:
 *  1. Sending Control Messages to the Robots
 *      * Alive Robots should be receiving real commands
 *      * Non-responsive (dead) robots should receive stop commands
 * 2. Receiving Robot Status Messages and Publish to the robot status topic
 * 3. Calculate Alive Robots and Publish to the alive robots topic
 */
class Radio : public rclcpp::Node {
public:
    Radio();

protected:
    /**
     * @brief Send a control message to all robots. This will be called every tick by the radio
     * to send the most recent control message for each robot.  The radio parent node will handle
     * sending stop commands to robots that have not received a new command for a while by
     * overwriting the most recent control message for that robot with a stop command.
     *
     * @param messages The most recent control message for each robot. The index of the array
     * corresponds to the robot id.
     */
    virtual void send_control_messages(const std::array<ControlMessage, kNumShells>& messages) {
        for (size_t robot_id = 0; robot_id < kNumShells; robot_id++) {
            const auto& message = messages.at(robot_id);
            if (message.motion_setpoint && message.manipulator_setpoint) {
                send_control_message(static_cast<int>(robot_id), *message.motion_setpoint,
                                     *message.manipulator_setpoint);
            }
        }
    }
    /**
     * @brief Send a control message to the corresponding robot.
     *
     * @param robot_id The robot to send to
     * @param motion The (x (m/s), y (m/s), z (rad/s)) velocities for the robot to move at
     * @param manipulator The Shoot Mode, Trigger Mode, Kick Speed, and Dribbler Speed for the Robot
     */
    virtual void send_control_message(
        uint8_t robot_id, const rj_control_msgs::msg::MotionSetpoint& motion,
        const rj_control_msgs::msg::ManipulatorSetpoint& manipulator) = 0;

    /**
     * @brief Poll the receiver service for Messages.
     *
     */
    virtual void poll_receive() = 0;

    /**
     * @brief Switch the team this radio is sending data to.
     *
     * @param blue_team Are we going to be sending to the blue team?
     */
    virtual void switch_team(bool blue_team) = 0;

    /**
     * @brief Wrapper over the local publisher to publish a robot status for a given robot
     *
     * @param robot_id The robot id of the robot, whose status to publish
     * @param robot_status The status of the robot
     */
    void publish_robot_status(int robot_id, const rj_radio_msgs::msg::RobotStatus& robot_status);

    /**
     * @brief Wrapper over the private publisher to publish a message containing alive robots
     *
     * @param alive_robots A message containing the alive robots
     */
    void publish_alive_robots(const rj_radio_msgs::msg::AliveRobots& alive_robots);

    bool blue_team() const;

    // Kicker/dribbler limits for packet conversion (robot.* in the /radio params)
    RobotHardwareParams hardware_params_{};
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
        hardware_params_callback_handle_;

private:
    /**
     * @brief Poll the receiver and send empty motion commands to robots that software has
     * not updated for a long time.
     *
     */
    void tick();
    // Time between consecutive calls to tick(). 10 milliseconds = 100Hz
    std::chrono::milliseconds tick_period_ = std::chrono::milliseconds(10);
    // Ros timer to trigger tick every tick_period
    rclcpp::TimerBase::SharedPtr tick_timer_;

    // The position of each robot
    std::array<strategy::Positions, kNumShells> positions_;

    // Ros publishers to send robot statuses
    std::array<rclcpp::Publisher<rj_radio_msgs::msg::RobotStatus>::SharedPtr, kNumShells>
        robot_status_pubs_;

    // Ros publisher to update alive robots
    rclcpp::Publisher<rj_radio_msgs::msg::AliveRobots>::SharedPtr alive_robots_pub_;

    // Ros subscribers to receive velocity commands, which are sent to the robot
    std::array<rclcpp::Subscription<rj_control_msgs::msg::MotionSetpoint>::SharedPtr, kNumShells>
        motion_subs_;
    // Ros subscribers to receive auxillary control (i.e. shoot_mode, trigger_mode, kick_speed, and
    // dribbler_speed) which are stored and sent to the robot
    std::array<rclcpp::Subscription<rj_control_msgs::msg::ManipulatorSetpoint>::SharedPtr,
               kNumShells>
        manipulator_subs_;
    // Last Update Timestamps (per robot)
    std::array<RJ::Time, kNumShells> last_updates_ = {};
    // The most recent control message for each robot
    std::array<ControlMessage, kNumShells> robot_control_messages_ = {};

    // Ros subscriber for the team's color.
    rclcpp::Subscription<rj_referee_msgs::msg::TeamColor>::SharedPtr team_color_sub_;
    // Whether or not the current team color is blue
    bool blue_team_;
    // Seconds without an update before a robot is treated as disconnected (/radio timeout)
    double param_timeout_{0};

    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr timeout_callback_handle_;
};

}  // namespace radio
