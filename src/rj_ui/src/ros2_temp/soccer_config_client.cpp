#include "rj_ui/ros2_temp/soccer_config_client.hpp"

namespace ros2_temp {
SoccerConfigClient::SoccerConfigClient(Context* context) : context_{context} {
    node_ = std::make_shared<rclcpp::Node>("soccer_config_client");
    executor_.add_node(node_);

    game_settings_sub_ = node_->create_subscription<GameSettings::Msg>(
        referee::topics::kGameSettingsTopic, rclcpp::QoS(1).transient_local(),
        [this](GameSettings::Msg::ConstSharedPtr msg) {
            std::lock_guard<std::mutex> guard{mutex_};
            game_settings_ = *msg;
            has_game_settings_ = true;
        });

    field_dimensions_sub_ = node_->create_subscription<FieldDimensions::Msg>(
        vision_filter::topics::kFieldDimensionsTopic, rclcpp::QoS(1).transient_local(),
        [this](FieldDimensions::Msg::ConstSharedPtr msg) {
            std::lock_guard<std::mutex> guard{mutex_};
            field_dimensions_ = *msg;
            has_field_dimensions_ = true;
        });

    worker_ = std::thread{&SoccerConfigClient::spin, this};
}

SoccerConfigClient::~SoccerConfigClient() {
    executor_.cancel();
    if (worker_.joinable()) {
        worker_.join();
    }
}

void SoccerConfigClient::spin() { executor_.spin(); }

void SoccerConfigClient::run() {
    std::lock_guard<std::mutex> guard{mutex_};

    // Check if it is connected, otherwise the below calls are invalid.
    if (!has_field_dimensions_ || !has_game_settings_) {
        return;
    }

    rclcpp::TypeAdapter<GameSettings, GameSettings::Msg>::convert_to_custom(
        game_settings_, context_->game_settings);
    rclcpp::TypeAdapter<FieldDimensions, FieldDimensions::Msg>::convert_to_custom(
        field_dimensions_, context_->field_dimensions);
}
}  // namespace ros2_temp
