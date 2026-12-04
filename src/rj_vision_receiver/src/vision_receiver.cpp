#include "rj_vision_receiver/vision_receiver.hpp"

#include <cmath>
#include <stdexcept>

#include <spdlog/spdlog.h>

#include <rj_ros_common/ros_params.hpp>
#include <rj_ros_common/topic_names.hpp>

namespace vision_receiver {
using boost::asio::ip::udp;

namespace {
// SSL-Vision sends distances in millimeters; FieldDimensions uses meters.
constexpr float kMmToM = 0.001f;

/**
 * @brief Given the current config on which half we are enabling vision on,
 * return whether the x coordinate lies in an enabled half. Used to remove
 * irrelevant robots (ie. a different team practicing on the other half).
 */
bool in_used_half(const config_client::GameSettingsMsg& game_settings, double x) {
    const bool defend_plus_x = game_settings.defend_plus_x;
    const bool in_our_half = (defend_plus_x && x > 0) || (!defend_plus_x && x < 0);
    const bool in_their_half = !in_our_half;

    return (game_settings.use_their_half && in_their_half) ||
           (game_settings.use_our_half && in_our_half);
}

/**
 * @brief Converts the detections in @p source that lie in a used half and
 * appends them to @p target.
 */
template <typename ProtoT, typename MsgT>
void convert_in_used_half(const google::protobuf::RepeatedPtrField<ProtoT>& source,
                          std::vector<MsgT>& target,
                          const config_client::GameSettingsMsg& game_settings) {
    target.reserve(source.size());
    for (const ProtoT& detection : source) {
        if (in_used_half(game_settings, detection.x())) {
            rclcpp::TypeAdapter<ProtoT, MsgT>::convert_to_ros_message(detection,
                                                                      target.emplace_back());
        }
    }
}
}  // namespace

VisionReceiver::VisionReceiver() : Node{"vision_receiver"}, config_{this}, socket_{io_context_} {
    recv_buffer_.resize(65536);

    // 10006 for real vision (per SSL rulebook), 10020 for the ER-Force sim.
    const int port = declare_required_param<int>(
        *this, "port",
        "UDP port to receive SSL vision packets on (10006 real, 10020 ER-Force sim)");
    SPDLOG_INFO("VisionReceiver port: {}", port);

    open_socket(port);

    detection_frame_pub_ = create_publisher<DetectionFrameMsg>(topics::kDetectionFrameTopic, 10);

    // Spin off threads for the networking part and the publishing part.
    network_thread_ = std::thread{&VisionReceiver::receive_thread, this};
    publish_thread_ = std::thread{&VisionReceiver::publish_thread, this};

    rclcpp::on_shutdown([this]() {
        network_thread_.join();
        publish_thread_.join();
    });
}

void VisionReceiver::receive_thread() {
    while (rclcpp::ok()) {
        io_context_.run_for(kTimeout);
    }
}

void VisionReceiver::publish_thread() {
    // Block wait until either ConfigClient is connected or rclcpp::ok returns
    // false.
    if (!config_.wait_until_connected()) {
        return;
    }

    while (rclcpp::ok()) {
        process_one_packet();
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

void VisionReceiver::process_one_packet() {
    StampedSSLWrapperPacket::UniquePtr packet;
    if (!packets_.try_get(packet, kTimeout)) {
        return;
    }

    if (packet->wrapper.has_geometry()) {
        update_field_dimensions(packet->wrapper.geometry().field());
    }

    if (packet->wrapper.has_detection()) {
        DetectionFrameMsg::UniquePtr detection_frame_msg = std::make_unique<DetectionFrameMsg>(
            construct_ros_msg(packet->wrapper.detection(), packet->receive_time));
        sync_detection_timestamp(detection_frame_msg.get(), packet->receive_time);

        detection_frame_pub_->publish(std::move(detection_frame_msg));
    }
}

DetectionFrameMsg VisionReceiver::construct_ros_msg(const SSL_DetectionFrame& frame,
                                                    const rclcpp::Time& received_time) const {
    DetectionFrameMsg msg{};

    msg.frame_number = frame.frame_number();
    msg.t_capture = to_ros_time(frame.t_capture());
    msg.t_sent = to_ros_time(frame.t_sent());
    msg.t_received = received_time;
    msg.camera_id = frame.camera_id();

    const config_client::GameSettingsMsg& game_settings = config_.game_settings();
    convert_in_used_half(frame.balls(), msg.balls, game_settings);
    convert_in_used_half(frame.robots_blue(), msg.robots_blue, game_settings);
    convert_in_used_half(frame.robots_yellow(), msg.robots_yellow, game_settings);

    return msg;
}

rclcpp::Time VisionReceiver::to_ros_time(double time_since_epoch_s) {
    const auto seconds = static_cast<int32_t>(time_since_epoch_s);
    const auto nanoseconds = static_cast<uint32_t>((time_since_epoch_s - seconds) * 1e9);
    if (time_since_epoch_s < 0) {
        return rclcpp::Time{0, 0, RCL_ROS_TIME};
    }
    return rclcpp::Time{seconds, nanoseconds, RCL_ROS_TIME};
}

void VisionReceiver::sync_detection_timestamp(DetectionFrameMsg* frame,
                                              const rclcpp::Time& receive_time) {
    // Assume that the frame was sent when we received it, so offset the capture
    // time by the difference (ie. estimated drift in clock between this
    // computer and the vision computer).
    frame->t_capture = receive_time - frame->t_sent + frame->t_capture;
    frame->t_sent = receive_time;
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

    // Parse the protobuf message and tack on the receive time.
    StampedSSLWrapperPacket::UniquePtr stamped_packet = std::make_unique<StampedSSLWrapperPacket>();
    stamped_packet->receive_time = get_clock()->now();
    if (!stamped_packet->wrapper.ParseFromArray(recv_buffer_.data(), num_bytes)) {
        RCLCPP_ERROR_STREAM(get_logger(), "Got bad packet of " << num_bytes << " bytes from "
                                                               << sender_endpoint_.address() << ":"
                                                               << sender_endpoint_.port());
        return;
    }

    packets_.push(std::move(stamped_packet));
}

std::optional<FieldDimensions> VisionReceiver::parse_field_dimensions(
    const SSL_GeometryFieldSize& field_size, float border) {
    if (field_size.field_lines_size() == 0) {
        return std::nullopt;
    }

    const SSL_FieldCircularArc* center_circle = nullptr;
    for (const SSL_FieldCircularArc& arc : field_size.field_arcs()) {
        if (arc.type() == CenterCircle || arc.name() == "CenterCircle") {
            center_circle = &arc;
        }
    }

    // The line thickness, in meters. Vision reports the center of each line,
    // so half of it is added to the center circle to reach its outside edge.
    const float line_width = field_size.field_lines(0).thickness() * kMmToM;
    if (center_circle == nullptr || line_width == 0) {
        return std::nullopt;
    }

    const FieldDimensions defaults{};
    float penalty_short_dist = defaults.penalty_short_dist();
    float penalty_long_dist = defaults.penalty_long_dist();
    float goal_flat = defaults.goal_flat();

    if (field_size.has_penalty_area_depth() && field_size.has_penalty_area_width()) {
        penalty_short_dist = field_size.penalty_area_depth() * kMmToM;
        penalty_long_dist = field_size.penalty_area_width() * kMmToM;
        goal_flat = penalty_long_dist;
    } else {
        // Older SSL-Vision versions only describe the penalty area as lines.
        for (const SSL_FieldLineSegment& line : field_size.field_lines()) {
            if (line.type() == RightPenaltyStretch || line.name() == "RightPenaltyStretch") {
                penalty_long_dist = std::abs(line.p2().y() - line.p1().y()) * kMmToM;
                goal_flat = penalty_long_dist;
            } else if (line.type() == RightFieldRightPenaltyStretch ||
                       line.name() == "RightFieldRightPenaltyStretch") {
                penalty_short_dist = std::abs(line.p2().x() - line.p1().x()) * kMmToM;
            }
        }
    }

    const float length = field_size.field_length() * kMmToM;
    const float width = field_size.field_width() * kMmToM;
    const float center_radius = center_circle->radius() * kMmToM + line_width / 2;

    return FieldDimensions{length,
                           width,
                           border,
                           line_width,
                           field_size.goal_width() * kMmToM,
                           field_size.goal_depth() * kMmToM,
                           defaults.goal_height(),
                           penalty_short_dist,
                           penalty_long_dist,
                           center_radius,
                           center_radius * 2,
                           goal_flat,
                           length + border * 2,
                           width + border * 2};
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

    FieldDimensions::Msg msg;
    rclcpp::TypeAdapter<FieldDimensions, FieldDimensions::Msg>::convert_to_ros_message(
        *field_dimensions, msg);
    if (msg == last_field_dimensions_) {
        return;
    }

    config_.update_field_dimensions(msg);
    last_field_dimensions_ = msg;
}
}  // namespace vision_receiver
