#pragma once
#include <utility>
#include <vector>

#include <rj_common/game_constants.hpp>
#include <rj_geometry/ssl_robot_constants.hpp>
#include <rj_time/time_adapters.hpp>
#include <rj_vision_filter/ball/camera_ball.hpp>
#include <rj_vision_filter/robot/camera_robot.hpp>
#include <rj_vision_msgs/msg/detection_frame.hpp>

namespace vision_filter {
using DetectionFrameMsg = rj_vision_msgs::msg::DetectionFrame;

/**
 * Simple non-protobuf object representing a camera frame
 */
class CameraFrame {
public:
    /**
     * Creates a camera frame directly from the protobuf packets
     *
     * @param t_capture Time the frame was captured
     * @param camera_id ID of the camera this frame corresponds to
     * @param camera_balls Unsorted list of ball detections
     * @param camera_robots_yellow Unsorted list of yellow team robot detections
     * @param camera_robots_blue Unsorted list of blue team robot detections
     */
    CameraFrame(RJ::Time t_capture, int camera_id,
                std::vector<CameraBall> camera_balls,
                std::vector<CameraRobot> camera_robots_yellow,
                std::vector<CameraRobot> camera_robots_blue)
        : t_capture(t_capture),
          camera_id(camera_id),
          camera_balls(std::move(camera_balls)),
          camera_robots_yellow(std::move(camera_robots_yellow)),
          camera_robots_blue(std::move(camera_robots_blue)) {}

    /**
     * @brief Constructor from DetectionFrameMsg.
     * @param msg
     */
    CameraFrame(const DetectionFrameMsg& msg, const rj_geometry::TransformMatrix& world_to_team,
                double team_angle)
        : t_capture{[](const builtin_interfaces::msg::Time& stamp) {
              RJ::Time time;
              rclcpp::TypeAdapter<RJ::Time, builtin_interfaces::msg::Time>::convert_to_custom(stamp,
                                                                                              time);
              return time;
          }(msg.t_capture)},
          camera_id{static_cast<int>(msg.camera_id)},
          camera_balls{},
          camera_robots_yellow{},
          camera_robots_blue{} {
        for (const DetectionBallMsg& ball_msg : msg.balls) {
            camera_balls.emplace_back(t_capture, ball_msg, world_to_team);
        }

        for (const DetectionRobotMsg& robot_msg : msg.robots_blue) {
            camera_robots_blue.emplace_back(t_capture, robot_msg, world_to_team,
                                          team_angle);
        }
        for (const DetectionRobotMsg& robot_msg : msg.robots_yellow) {
            camera_robots_yellow.emplace_back(t_capture, robot_msg, world_to_team,
                                            team_angle);
        }
    }

    RJ::Time t_capture;
    int camera_id;
    std::vector<CameraBall> camera_balls;
    std::vector<CameraRobot> camera_robots_yellow;
    std::vector<CameraRobot> camera_robots_blue;
};
}  // namespace vision_filter
