#pragma once

#include <optional>

#include <rclcpp/time.hpp>

#include <rj_config_client/config_client.hpp>
#include <rj_protos/vision/ssl_vision_wrapper.pb.h>
#include <rj_vision_filter/field_dimensions.hpp>
#include <rj_vision_msgs/msg/detection_frame.hpp>

namespace vision_receiver {
using DetectionFrameMsg = rj_vision_msgs::msg::DetectionFrame;
using DetectionBallMsg = rj_vision_msgs::msg::DetectionBall;
using DetectionRobotMsg = rj_vision_msgs::msg::DetectionRobot;

/**
 * @brief Converts from the janky floating point time that is used in
 * SSL_DetectionFrame to a proper time that uses integers.
 * @param time_since_epoch_s Floating point time. Negative times become 0.
 * @return rclcpp::Time
 */
rclcpp::Time to_ros_time(double time_since_epoch_s);

/**
 * @brief "Syncs" up the timestamp of the proto (because the computer clock
 * isn't necessarily synchronized with the vision computer's clock) by
 * assuming that the vision packet was sent when we received it with 0
 * latency.
 * @param frame The frame whose t_capture and t_sent are shifted.
 * @param receive_time The time we received the message on this computer.
 */
void sync_detection_timestamp(DetectionFrameMsg* frame, const rclcpp::Time& receive_time);

/**
 * @brief Given the current config on which half we are enabling vision on,
 * return whether the x coordinate lies in an enabled half. Used to remove
 * irrelevant robots (ie. a different team practicing on the other half).
 * @param game_settings The current game settings.
 * @param x The x coordinate, in SSL-Vision coordinates.
 * @return Whether the x coordinate lies in an enabled half.
 */
bool in_used_half(const config_client::GameSettingsMsg& game_settings, double x);

/**
 * @brief Converts from a SSL_DetectionFrame to a DetectionFrameMsg, keeping
 * only the balls and robots in an enabled half.
 * @param frame The detection frame from SSL-Vision.
 * @param received_time Time that this packet was received.
 * @param game_settings The current game settings.
 * @return The converted frame, with SSL-Vision's own timestamps.
 */
DetectionFrameMsg construct_detection_frame(const SSL_DetectionFrame& frame,
                                            const rclcpp::Time& received_time,
                                            const config_client::GameSettingsMsg& game_settings);

/**
 * @brief Converts SSL-Vision field geometry to FieldDimensions.
 *
 * Penalty area sizes come from the penalty_area_* fields when vision sends
 * them, then from the named penalty lines, then from the FieldDimensions
 * defaults.
 * @param field_size The geometry from SSL-Vision, in millimeters.
 * @param border The field border to use, in meters. SSL-Vision does not
 * send the border we use.
 * @return The field dimensions, or std::nullopt if the geometry has no
 * field lines, no center circle, or zero line thickness.
 */
std::optional<FieldDimensions> parse_field_dimensions(const SSL_GeometryFieldSize& field_size,
                                                      float border);
}  // namespace vision_receiver
