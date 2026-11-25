#pragma once

#include <cmath>
#include <cstdint>

#include <boost/asio.hpp>
#include <spdlog/spdlog.h>

#include <rj_common/network.hpp>
#include <rj_common/time.hpp>
#include <rj_protos/ssl_simulation_control.pb.h>
#include <rj_protos/ssl_simulation_robot_control.pb.h>
#include <rj_protos/ssl_simulation_robot_feedback.pb.h>
#include <rj_radio_msgs/msg/alive_robots.hpp>
#include <rj_ui_msgs/srv/sim_placement.hpp>

#include "rj_radio/radio.hpp"

namespace radio {

/**
 * @brief Radio IO with robots in the simulator
 */
class SimRadio : public Radio {
public:
    SimRadio(bool blue_team = false);

protected:
    // Send a control message to all robots. This will be called every tick by the radio
    void send_control_messages(const std::array<ControlMessage, kNumShells>& messages) override;

    // Send a control message to a specific robot
    void send_control_message(
        uint8_t robot_id, const rj_control_msgs::msg::MotionSetpoint& motion,
        const rj_control_msgs::msg::ManipulatorSetpoint& manipulator) override;

    // Poll the asynchronous receiver
    void poll_receive() override;

    // Switch teams and let the UI know
    void switch_team(bool blue_team) override;

private:
    /**
     * @brief Set the asynchronous receive callback to receive a packet from the simulator.
     * This will call receive_packet when a packet is received.
     *
     */
    void start_receive();

    /**
     * @brief Receive a packet from the simulator and publish the robot status for
     * each robot
     *
     * @param error A possible error from the asynchronous receive
     * @param num_bytes The number of bytes received
     */
    void receive_packet(const boost::system::error_code& error, size_t num_bytes);

    /**
     * @brief Reveal all robots that have an id < visible_robots.
     *
     * @param visible_robots The number of robots (per team) that should be visible
     */
    void reveal_robots(int visible_robots);

    /**
     * @brief Send a command to the simulator (this is for ball placement, robot placement,
     * and revealing robots)
     *
     * @param cmd The command to send the simulator
     */
    void send_sim_command(const SimulatorCommand& cmd);

    // Timer to publish alive robots (i.e. all robots are alive)
    rclcpp::TimerBase::SharedPtr alive_robots_timer_;
    std::array<bool, kNumShells> alive_robots_{};
    rclcpp::Publisher<rj_radio_msgs::msg::AliveRobots>::SharedPtr alive_robots_pub_;

    boost::asio::io_service io_service_;
    boost::asio::ip::udp::socket socket_;

    // The number of robots (per team) that are visible in the sim.
    // This is set via a ROS parameter, and is used to determine what robots
    // to hide in the simulator
    int param_visible_robots_ = kNumShells;

    // created based on ROS param given from Radio superclass
    std::string param_radio_interface_;
    boost::asio::ip::address_v4 address_;
    boost::asio::ip::udp::endpoint sim_control_endpoint_;
    boost::asio::ip::udp::endpoint robot_control_endpoint_;

    std::vector<char> buffer_;

    rclcpp::Service<rj_ui_msgs::srv::SimPlacement>::SharedPtr sim_placement_service_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr interface_callback_handle_;
};

}  // namespace radio
