#include <mutex>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include <rj_common/context.hpp>
#include <rj_common/field_dimensions.hpp>
#include <rj_common/game_settings.hpp>
#include <rj_common/topic_names.hpp>
#include <rj_referee_msgs/msg/game_settings.hpp>
#include <rj_vision_msgs/msg/field_dimensions.hpp>

namespace ros2_temp {

/**
 * @brief Temporary class for allowing Processor to access the configs in
 * ConfigClient. Will be removed when everything is properly migrated to ROS2.
 */
class SoccerConfigClient {
public:
    SoccerConfigClient(Context* context);
    ~SoccerConfigClient();

    /**
     * @brief Updates config_server with the current values of GameSettings and
     * FieldDimensions, spins config_client_, then sets context with the values
     * of FieldDimensions in context.
     */
    void run();

private:
    Context* context_;
    std::shared_ptr<rclcpp::Node> node_;
    rclcpp::executors::SingleThreadedExecutor executor_;
    mutable std::mutex mutex_;
    std::thread worker_;

    /**
     * @brief Calls executor_.spin().
     */
    void spin();

    /**
     * @brief Subscriber for GameSettings msgs
     */
    rclcpp::Subscription<GameSettings::Msg>::SharedPtr game_settings_sub_;

    /**
     * @brief Subscriber for FieldDimensions msgs
     */
    rclcpp::Subscription<FieldDimensions::Msg>::SharedPtr field_dimensions_sub_;

    /**
     * @brief The current game settings
     */
    GameSettings::Msg game_settings_{};

    /**
     * Whether or not we have up-to-date game settings
     */
    bool has_game_settings_ = false;

    /**
     * @brief The field dimensions
     */
    FieldDimensions::Msg field_dimensions_{};

    /**
     * Whether or not we've recieved the field dimensions from the vision filter
     */
    bool has_field_dimensions_ = false;

};
}  // namespace ros2_temp
