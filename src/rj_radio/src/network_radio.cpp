#include "rj_radio/network_radio.hpp"

#include "rj_radio/network_radio/conversions.hpp"

using namespace boost::asio;
using ip::udp;

namespace radio {

NetworkRadio::NetworkRadio()
    : send_buffers_(kNumShells),
      control_message_socket_(io_service_),
      robot_status_socket_(io_service_),
      alive_robots_socket_(io_service_) {
    control_message_socket_.open(udp::v4());
    control_message_socket_.bind(udp::endpoint(udp::v4(), kControlMessageSocketPort));

    robot_status_socket_.open(udp::v4());
    robot_status_socket_.bind(udp::endpoint(udp::v4(), kRobotStatusMessageSocketPort));

    alive_robots_socket_.open(udp::v4());
    alive_robots_socket_.bind(udp::endpoint(udp::v4(), kAliveRobotsMessageSocketPort));

    start_robot_status_receive();
    start_alive_robots_receive();
    std::fill(dead_ticks_.begin(), dead_ticks_.end(), 0);
}

void NetworkRadio::start_robot_status_receive() {
    robot_status_socket_.async_receive_from(
        boost::asio::buffer(robot_status_buffer_), robot_status_endpoint_,
        [this](const boost::system::error_code& error, size_t num_bytes) {
            receive_robot_status(error, num_bytes);
        });
}

void NetworkRadio::start_alive_robots_receive() {
    alive_robots_socket_.async_receive_from(
        boost::asio::buffer(alive_robots_buffer_), alive_robots_endpoint_,
        [this](const boost::system::error_code& error, size_t num_bytes) {
            receive_alive_robots(error, num_bytes);
        });
}

void NetworkRadio::send_control_message(
    uint8_t robot_id, const rj_control_msgs::msg::MotionSetpoint& motion,
    const rj_control_msgs::msg::ManipulatorSetpoint& manipulator) {
    // Build the control packet for this robot.
    std::array<uint8_t, sizeof(RobotControlMessage)>& forward_packet_buffer =
        send_buffers_[robot_id];

    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast)
    auto* body = reinterpret_cast<RobotControlMessage*>(&forward_packet_buffer[0]);
    rclcpp::TypeAdapter<RobotControlMessage, radio::NetworkRadioCommand>::convert_to_custom(
        radio::NetworkRadioCommand{
            static_cast<int>(robot_id),
            std::make_shared<rj_control_msgs::msg::MotionSetpoint>(motion),
            std::make_shared<rj_control_msgs::msg::ManipulatorSetpoint>(manipulator),
            hardware_params_},
        *body);

    control_message_socket_.async_send_to(
        boost::asio::buffer(forward_packet_buffer), control_message_endpoint_,
        [](const boost::system::error_code& error, [[maybe_unused]] std::size_t num_bytes) {
            if (static_cast<bool>(error)) {
                SPDLOG_ERROR("Error Sending: {}", error.message());
            }
        });
}

void NetworkRadio::poll_receive() {
    // Let boost::asio handle callbacks
    io_service_.poll();
}

void NetworkRadio::switch_team([[maybe_unused]] bool blue_team) {}

void NetworkRadio::receive_robot_status(const boost::system::error_code& error, size_t num_bytes) {
    if (static_cast<bool>(error)) {
        SPDLOG_ERROR("Error Receiving Robot Status: {}.", error.message());
        start_robot_status_receive();
        return;
    }
    if (num_bytes != sizeof(RobotStatusMessage)) {
        SPDLOG_ERROR("Invalid packet length: expected {}, got {}", sizeof(RobotStatusMessage),
                     num_bytes);
        start_robot_status_receive();
        return;
    }

    rj_radio_msgs::msg::RobotStatus robot_status;
    auto* msg = reinterpret_cast<RobotStatusMessage*>(&robot_status_buffer_[0]);
    rclcpp::TypeAdapter<RobotStatusMessage,
                        rj_radio_msgs::msg::RobotStatus>::convert_to_ros_message(*msg,
                                                                                 robot_status);

    int robot_id = msg->robot_id;
    publish_robot_status(robot_id, robot_status);

    // Restart receiving
    start_robot_status_receive();
}

void NetworkRadio::receive_alive_robots(const boost::system::error_code& error, size_t num_bytes) {
    if (static_cast<bool>(error)) {
        SPDLOG_ERROR("Error Receiving Alive Robots: {}", error.message());
        start_alive_robots_receive();
        return;
    }

    if (num_bytes != 2) {
        SPDLOG_ERROR("Invalid Packet Length: expected {}, got {}", 2, num_bytes);
        start_alive_robots_receive();
        return;
    }

    uint16_t alive = (alive_robots_buffer_[0] << 8) | (alive_robots_buffer_[0]);
    for (uint8_t robot_id = 0; robot_id < kNumShells; robot_id++) {
        if ((alive & (1 << robot_id)) != 0) {
            dead_ticks_[robot_id] = 0;
        } else {
            dead_ticks_[robot_id]++;
        }

        alive_robots_[robot_id] = dead_ticks_[robot_id] <= kDeadTickTimeout;
    }
    rj_radio_msgs::msg::AliveRobots alive_message{};
    alive_message.alive_robots = alive_robots_;
    publish_alive_robots(alive_message);

    // Restart Receiving
    start_alive_robots_receive();
}

}  // namespace radio

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    auto radio = std::make_shared<radio::NetworkRadio>();
    rclcpp::spin(radio);
}
