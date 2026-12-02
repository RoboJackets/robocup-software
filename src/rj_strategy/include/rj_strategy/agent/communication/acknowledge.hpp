#pragma once

#include <mutex>
#include <string>
#include <variant>
#include <vector>

#include <rclcpp/type_adapter.hpp>

#include <rj_strategy_msgs/msg/acknowledge.hpp>
#include <rj_time/time_adapters.hpp>

namespace strategy::communication {

struct Acknowledge {
    uint32_t response_uid;
};

bool operator==(const Acknowledge& a, const Acknowledge& b);
void generate_uid(Acknowledge& response);

}  // namespace strategy::communication

namespace rclcpp {

template <>
struct TypeAdapter<strategy::communication::Acknowledge, rj_strategy_msgs::msg::Acknowledge> {
    using is_specialized = std::true_type;
    using custom_type = strategy::communication::Acknowledge;
    using ros_message_type = rj_strategy_msgs::msg::Acknowledge;

    static void convert_to_ros_message(const custom_type& source, ros_message_type& destination) {
        destination.response_uid = source.response_uid;
    }

    static void convert_to_custom(const ros_message_type& source, custom_type& destination) {
        destination = strategy::communication::Acknowledge{source.response_uid};
    }
};

}  // namespace rclcpp
