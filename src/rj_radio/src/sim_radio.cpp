#include "rj_radio/sim_radio.hpp"

#include <rj_common/ros_params.hpp>

#include "rj_radio/sim_radio/conversions.hpp"

using namespace boost::asio;

namespace radio {

SimRadio::SimRadio(bool blue_team)
    : Radio(),
      socket_(io_service_, ip::udp::endpoint(ip::udp::v4(), blue_team ? kSimBlueStatusPort
                                                                      : kSimYellowStatusPort)) {
    /* IP addr our radio should bind to
     * see PR #1887 for last time this file was used w/ external interface
     * run ifconfig to see list of interfaces on this computer

     * NOTE: on field comp, make sure this IP is "172.16.1.1" (router IP)
     * on sim, make sure this IP is "127.0.0.1" (localhost)
     */
    param_radio_interface_ = declare_required_param<std::string>(
        *this, "interface", "IP address of the simulator to send robot commands to");
    param_visible_robots_ = declare_required_param<int>(
        *this, "visible_robots", "Number of robots (per team) that should be visible in the sim");
    address_ = boost::asio::ip::make_address(param_radio_interface_).to_v4();
    robot_control_endpoint_ =
        ip::udp::endpoint(address_, blue_team ? kSimBlueCommandPort : kSimYellowCommandPort);
    sim_control_endpoint_ = ip::udp::endpoint(address_, kSimCommandPort);

    interface_callback_handle_ =
        add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& params) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;

            for (const auto& param : params) {
                if (param.get_name() == "interface") {
                    param_radio_interface_ = param.as_string();
                    address_ = ip::make_address(param_radio_interface_).to_v4();
                    robot_control_endpoint_ = ip::udp::endpoint(
                        address_, this->blue_team() ? kSimBlueCommandPort : kSimYellowCommandPort);
                    sim_control_endpoint_ = ip::udp::endpoint(address_, kSimCommandPort);
                } else if (param.get_name() == "visible_robots") {
                    param_visible_robots_ = param.as_int();
                    // Assume visible robots are alive in sim
                    for (uint8_t robot_id = 0; robot_id < param_visible_robots_; robot_id++) {
                        alive_robots_[robot_id] = true;
                    }
                    reveal_robots(param_visible_robots_);
                }
            }

            return result;
        });

    alive_robots_pub_ = this->create_publisher<rj_radio_msgs::msg::AliveRobots>(
        topics::kAliveRobotsTopic, rclcpp::QoS(1));

    alive_robots_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() {
        rj_radio_msgs::msg::AliveRobots alive_message{};
        alive_message.alive_robots = alive_robots_;
        publish_alive_robots(alive_message);
    });

    buffer_.resize(1024);
    start_receive();

    sim_placement_service_ = create_service<rj_ui_msgs::srv::SimPlacement>(
        sim::topics::kSimPlacementSrv,
        [this](const rj_ui_msgs::srv::SimPlacement::Request::SharedPtr request,  // NOLINT
               [[maybe_unused]] const rj_ui_msgs::srv::SimPlacement::Response::SharedPtr
                   response) {  // NOLINT
            SimulatorCommand cmd;
            rclcpp::TypeAdapter<SimulatorCommand,
                                rj_ui_msgs::srv::SimPlacement::Request>::convert_to_custom(*request,
                                                                                           cmd);
            send_sim_command(cmd);
        });

    // Make sure the correct number of robots are visible in the sim
    reveal_robots(param_visible_robots_);
}

void SimRadio::send_control_messages(const std::array<ControlMessage, kNumShells>& messages) {
    RobotControl sim_packet;

    for (size_t robot_id = 0; robot_id < kNumShells; robot_id++) {
        const auto& message = messages.at(robot_id);
        if (message.motion_setpoint && message.manipulator_setpoint) {
            rclcpp::TypeAdapter<RobotControl, radio::SimRadioCommand>::convert_to_custom(
                radio::SimRadioCommand{static_cast<int>(robot_id), message.motion_setpoint,
                                       message.manipulator_setpoint, hardware_params_},
                sim_packet);
        }
    }

    std::string out;
    if (sim_packet.SerializeToString(&out)) {
        socket_.send_to(boost::asio::buffer(out), robot_control_endpoint_);
    } else {
        SPDLOG_ERROR("Failed to serialize RobotControl packet");
    }
}

void SimRadio::send_control_message(uint8_t robot_id,
                                    const rj_control_msgs::msg::MotionSetpoint& motion,
                                    const rj_control_msgs::msg::ManipulatorSetpoint& manipulator) {
    RobotControl sim_packet;
    rclcpp::TypeAdapter<RobotControl, radio::SimRadioCommand>::convert_to_custom(
        radio::SimRadioCommand{
            static_cast<int>(robot_id),
            std::make_shared<rj_control_msgs::msg::MotionSetpoint>(motion),
            std::make_shared<rj_control_msgs::msg::ManipulatorSetpoint>(manipulator),
            hardware_params_},
        sim_packet);
    std::string out;
    sim_packet.SerializeToString(&out);

    socket_.send_to(buffer(out), robot_control_endpoint_);
}

void SimRadio::poll_receive() { io_service_.poll(); }

void SimRadio::start_receive() {
    // Set a receive callback
    socket_.async_receive(boost::asio::buffer(buffer_),
                          [this](const boost::system::error_code& error, std::size_t num_bytes) {
                              receive_packet(error, num_bytes);
                          });
}

void SimRadio::receive_packet(const boost::system::error_code& error, std::size_t num_bytes) {
    if (error.failed()) {
        SPDLOG_ERROR("Error receiving packet: {}", error.message());
        start_receive();
        return;
    }

    // Decode the robot control response packet
    RobotControlResponse packet;
    std::string data(buffer_.begin(), buffer_.begin() + num_bytes);
    if (!packet.ParseFromString(data)) {
        SPDLOG_ERROR("Failed to parse RobotControlResponse packet");
        start_receive();
        return;
    }

    for (int pkt_idx = 0; pkt_idx < packet.feedback_size(); pkt_idx++) {
        rj_radio_msgs::msg::RobotStatus status_ros;
        const RobotFeedback& sim_status = packet.feedback(pkt_idx);
        rclcpp::TypeAdapter<RobotFeedback, rj_radio_msgs::msg::RobotStatus>::convert_to_ros_message(
            sim_status, status_ros);
        publish_robot_status(status_ros.robot_id, status_ros);
    }

    // Start receiving the next packet
    start_receive();
}

void SimRadio::switch_team(bool blue_team) {
    if (socket_.is_open()) {
        // Send an empty control message to stop all robots before switching teams
        send_control_messages({});
        socket_.close();
    }

    socket_.open(ip::udp::v4());

    int status_port = blue_team ? kSimBlueStatusPort : kSimYellowStatusPort;
    // Bind to the localhost sim (if running on a network the commented line is the correct address
    // to use)
    socket_.bind(ip::udp::endpoint(ip::udp::v4(), status_port));
    // socket_.bind(ip::udp::endpoint(ip::make_address("172.25.0.11").to_v4(), status_port));

    // remake the robot_control_endpoint_ based on new team color
    robot_control_endpoint_ =
        ip::udp::endpoint(address_, blue_team ? kSimBlueCommandPort : kSimYellowCommandPort);
}

void SimRadio::send_sim_command(const SimulatorCommand& cmd) {
    std::string out;
    cmd.SerializeToString(&out);
    size_t bytes = socket_.send_to(boost::asio::buffer(out), sim_control_endpoint_);
    if (bytes == 0) {
        SPDLOG_ERROR("Sent 0 bytes.");
    }
}

void SimRadio::reveal_robots(int visible_robots) {
    SimulatorCommand cmd;
    auto* control = cmd.mutable_control();
    // Set the visibility of our robots
    for (size_t robot_id = 0; robot_id < kNumShells; robot_id++) {
        auto* robot_proto = control->add_teleport_robot();
        robot_proto->mutable_id()->set_id(robot_id);
        robot_proto->mutable_id()->set_team(blue_team() ? Team::BLUE : Team::YELLOW);
        if (robot_id < static_cast<size_t>(visible_robots)) {
            robot_proto->set_present(true);
        } else {
            robot_proto->set_present(false);
        }
    }
    // Set the visiblity of the opponent robots
    for (size_t robot_id = 0; robot_id < kNumShells; robot_id++) {
        auto* robot_proto = control->add_teleport_robot();
        robot_proto->mutable_id()->set_id(robot_id);
        robot_proto->mutable_id()->set_team(blue_team() ? Team::YELLOW : Team::BLUE);
        if (robot_id < static_cast<size_t>(visible_robots)) {
            robot_proto->set_present(true);
        } else {
            robot_proto->set_present(false);
        }
    }
    send_sim_command(cmd);
}

}  // namespace radio

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    auto radio = std::make_shared<radio::SimRadio>();
    rclcpp::spin(radio);
}
