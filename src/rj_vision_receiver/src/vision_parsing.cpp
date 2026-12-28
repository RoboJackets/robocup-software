#include "rj_vision_receiver/vision_parsing.hpp"

#include <cmath>
#include <vector>

#include "rj_vision_receiver/vision_conversions.hpp"

namespace vision_receiver {
namespace {
// SSL-Vision sends distances in millimeters; FieldDimensions uses meters.
constexpr float kMmToM = 0.001f;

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

rclcpp::Time to_ros_time(double time_since_epoch_s) {
    const auto seconds = static_cast<int32_t>(time_since_epoch_s);
    const auto nanoseconds = static_cast<uint32_t>((time_since_epoch_s - seconds) * 1e9);
    if (time_since_epoch_s < 0) {
        return rclcpp::Time{0, 0, RCL_ROS_TIME};
    }
    return rclcpp::Time{seconds, nanoseconds, RCL_ROS_TIME};
}

void sync_detection_timestamp(DetectionFrameMsg* frame, const rclcpp::Time& receive_time) {
    // Assume that the frame was sent when we received it, so offset the capture
    // time by the difference (ie. estimated drift in clock between this
    // computer and the vision computer).
    frame->t_capture = receive_time - frame->t_sent + frame->t_capture;
    frame->t_sent = receive_time;
}

bool in_used_half(const config_client::GameSettingsMsg& game_settings, double x) {
    const bool defend_plus_x = game_settings.defend_plus_x;
    const bool in_our_half = (defend_plus_x && x > 0) || (!defend_plus_x && x < 0);
    const bool in_their_half = !in_our_half;

    return (game_settings.use_their_half && in_their_half) ||
           (game_settings.use_our_half && in_our_half);
}

DetectionFrameMsg construct_detection_frame(const SSL_DetectionFrame& frame,
                                            const rclcpp::Time& received_time,
                                            const config_client::GameSettingsMsg& game_settings) {
    DetectionFrameMsg msg{};

    msg.frame_number = frame.frame_number();
    msg.t_capture = to_ros_time(frame.t_capture());
    msg.t_sent = to_ros_time(frame.t_sent());
    msg.t_received = received_time;
    msg.camera_id = frame.camera_id();

    convert_in_used_half(frame.balls(), msg.balls, game_settings);
    convert_in_used_half(frame.robots_blue(), msg.robots_blue, game_settings);
    convert_in_used_half(frame.robots_yellow(), msg.robots_yellow, game_settings);

    return msg;
}

std::optional<FieldDimensions> parse_field_dimensions(const SSL_GeometryFieldSize& field_size,
                                                      float border) {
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
}  // namespace vision_receiver
