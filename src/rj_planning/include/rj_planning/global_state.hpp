#pragma once

#include <memory>
#include <mutex>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <rj_geometry/shape.hpp>
#include <rj_referee/game_settings.hpp>
#include <rj_referee/play_state.hpp>
#include <rj_referee_msgs/msg/game_settings.hpp>
#include <rj_referee_msgs/msg/goalie_id.hpp>
#include <rj_ros_common/topic_names.hpp>
#include <rj_vision_filter/field_dimensions.hpp>
#include <rj_vision_filter/world_state.hpp>
#include <rj_vision_msgs/msg/field_dimensions.hpp>

namespace planning {

/**
 * Aggregates info from other ROS nodes into an unchanging "global state" for
 * each planner. Read-only (from PlannerNode's perspective).
 *
 * ("Global state" in quotes since many of these fields can be changed by other
 * nodes; however, to PlannerNode these are immutable.)
 */
class GlobalState {
public:
    GlobalState(rclcpp::Node* node);

    [[nodiscard]] PlayState play_state() const;
    [[nodiscard]] GameSettings game_settings() const;
    [[nodiscard]] int goalie_id() const;
    [[nodiscard]] std::vector<std::shared_ptr<rj_geometry::Shape>> def_area_obstacles() const;
    [[nodiscard]] const WorldState* world_state() const;
    [[nodiscard]] FieldDimensions field_dimensions() const;

private:
    rclcpp::Subscription<rj_referee_msgs::msg::PlayState>::SharedPtr play_state_sub_;
    rclcpp::Subscription<rj_referee_msgs::msg::GameSettings>::SharedPtr game_settings_sub_;
    rclcpp::Subscription<rj_referee_msgs::msg::GoalieID>::SharedPtr goalie_sub_;
    rclcpp::Subscription<rj_vision_msgs::msg::WorldState>::SharedPtr world_state_sub_;
    rclcpp::Subscription<rj_vision_msgs::msg::FieldDimensions>::SharedPtr field_dimensions_sub_;

    PlayState last_play_state_{PlayState::halt()};
    bool have_play_state_{};
    mutable std::mutex last_play_state_mutex_{};
    GameSettings last_game_settings_{};
    mutable std::mutex last_game_settings_mutex_{};
    int last_goalie_id_{};
    mutable std::mutex last_goalie_id_mutex_{};
    std::vector<std::shared_ptr<rj_geometry::Shape>> last_def_area_obstacles_{};
    mutable std::mutex last_def_area_obstacles_mutex_{};
    WorldState last_world_state_{};
    mutable std::mutex last_world_state_mutex_{};
    FieldDimensions last_field_dimensions_{};
    bool have_field_dimensions_{};
    mutable std::mutex last_field_dimensions_mutex_{};

    std::vector<std::shared_ptr<rj_geometry::Shape>> create_defense_area_obstacles();
    void set_field_obstacles();
};

}  // namespace planning
