#include "rj_vision_receiver/vision_receiver.hpp"

#include <stdexcept>

#include <spdlog/spdlog.h>

#include <rj_ros_common/ros_params.hpp>
#include <rj_ros_common/topic_names.hpp>

namespace vision_receiver {
using boost::asio::ip::udp;

VisionReceiver::VisionReceiver() : Node{"vision_receiver"}, config_{this}, socket_{io_context_} {
    recv_buffer_.resize(65536);

    // 10006 for real vision (per SSL rulebook), 10020 for the ER-Force sim.
    const int port = declare_required_param<int>(
        *this, "port",
        "UDP port to receive SSL vision packets on (10006 real, 10020 ER-Force sim)");
    SPDLOG_INFO("VisionReceiver port: {}", port);

    open_socket(port);

    detection_frame_pub_ = create_publisher<DetectionFrameMsg>(topics::kDetectionFrameTopic, 10);

    // rclcpp::spin occupies the main thread, so receive on a separate one.
    network_thread_ = std::thread{&VisionReceiver::receive_thread, this};

    rclcpp::on_shutdown([this]() { network_thread_.join(); });
}

void VisionReceiver::receive_thread() {
    // Packets need the game settings, so wait until either ConfigClient is
    // connected or rclcpp::ok returns false.
    if (!config_.wait_until_connected()) {
        return;
    }

    while (rclcpp::ok()) {
        io_context_.run_for(kTimeout);
    }
}

void VisionReceiver::open_socket(int port) {
    // Allow address reuse so multiple instances of the stack can listen on
    // the same multicast port.
    socket_.open(udp::v4());
    socket_.set_option(udp::socket::reuse_address(true));

    // Join on the kernel's default interface. See PR #2612 for the removed
    // option to pick a network interface.
    SPDLOG_INFO("VisionReceiver joining kSharedVisionSourceAddress: {}",
                kSharedVisionSourceAddress);
    socket_.set_option(boost::asio::ip::multicast::join_group(
        boost::asio::ip::make_address_v4(kSharedVisionSourceAddress)));

    boost::system::error_code bind_error;
    socket_.bind(udp::endpoint(udp::v4(), port),
                 bind_error);  // NOLINT(bugprone-unused-return-value)
    if (static_cast<bool>(bind_error)) {
        // Without vision the stack cannot run, so fail loudly instead of
        // running with no data.
        throw std::runtime_error("Failed to bind to vision port " + std::to_string(port) + ": " +
                                 bind_error.message());
    }

    // Start receiving. Note that this only listens once; any later receive
    // will call `start_receive` again to continue listening.
    start_receive();
}

void VisionReceiver::start_receive() {
    // Set a receive callback
    socket_.async_receive_from(
        boost::asio::buffer(recv_buffer_), sender_endpoint_,
        [this](const boost::system::error_code& error, std::size_t num_bytes) {
            // Handle the packet and then restart reception to allow new
            // incoming data
            receive_packet(error, num_bytes);
            start_receive();
        });
}

void VisionReceiver::receive_packet(const boost::system::error_code& error, std::size_t num_bytes) {
    if (static_cast<bool>(error)) {
        RCLCPP_ERROR_STREAM(get_logger(), "Vision receive failed with error: " << error.message());
        return;
    }

    const rclcpp::Time receive_time = get_clock()->now();
    SSL_WrapperPacket packet;
    if (!packet.ParseFromArray(recv_buffer_.data(), num_bytes)) {
        RCLCPP_ERROR_STREAM(get_logger(), "Got bad packet of " << num_bytes << " bytes from "
                                                               << sender_endpoint_.address() << ":"
                                                               << sender_endpoint_.port());
        return;
    }

    if (packet.has_geometry()) {
        update_field_dimensions(packet.geometry().field());
    }

    if (packet.has_detection()) {
        DetectionFrameMsg::UniquePtr detection_frame_msg = std::make_unique<DetectionFrameMsg>(
            construct_detection_frame(packet.detection(), receive_time, config_.game_settings()));
        sync_detection_timestamp(detection_frame_msg.get(), receive_time);

        detection_frame_pub_->publish(std::move(detection_frame_msg));
    }
}

void VisionReceiver::update_field_dimensions(const SSL_GeometryFieldSize& field_size) {
    // Some geometry packets carry only camera calibration, not the field.
    if (field_size.field_lines_size() == 0) {
        return;
    }

    const std::optional<FieldDimensions> field_dimensions =
        parse_field_dimensions(field_size, config_.field_dimensions().border);
    if (!field_dimensions.has_value()) {
        RCLCPP_ERROR(get_logger(),
                     "Error: failed to decode SSL geometry packet. Not resizing field.");
        return;
    }

    // Sent on every geometry packet so vision's geometry always wins; the
    // config server ignores sizes it already has.
    FieldDimensions::Msg msg;
    rclcpp::TypeAdapter<FieldDimensions, FieldDimensions::Msg>::convert_to_ros_message(
        *field_dimensions, msg);
    config_.update_field_dimensions(msg);
}
}  // namespace vision_receiver
