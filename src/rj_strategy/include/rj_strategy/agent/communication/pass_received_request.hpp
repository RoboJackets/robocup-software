#pragma once

#include <mutex>
#include <string>
#include <variant>
#include <vector>

#include <rclcpp/type_adapter.hpp>

#include <rj_time/time_adapters.hpp>

#include "rj_strategy_msgs/msg/pass_received_request.hpp"

namespace strategy::communication {

struct PassReceivedRequest {
    uint32_t request_uid;
    uint8_t from_robot_id;
};

bool operator==(const PassReceivedRequest& a, const PassReceivedRequest& b);
void generate_uid(PassReceivedRequest& request);

}  // namespace strategy::communication

namespace rclcpp {

template <>
struct TypeAdapter<strategy::communication::PassReceivedRequest,
                   rj_strategy_msgs::msg::PassReceivedRequest> {
    using is_specialized = std::true_type;
    using custom_type = strategy::communication::PassReceivedRequest;
    using ros_message_type = rj_strategy_msgs::msg::PassReceivedRequest;

    static void convert_to_ros_message(const custom_type& source, ros_message_type& destination) {
        destination.request_uid = source.request_uid;
        destination.from_robot_id = source.from_robot_id;
    }

    static void convert_to_custom(const ros_message_type& source, custom_type& destination) {
        destination =
            strategy::communication::PassReceivedRequest{source.request_uid, source.from_robot_id};
    }
};

}  // namespace rclcpp
