#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <boost/asio.hpp>
#include <rclcpp/rclcpp.hpp>

#include <rj_common/field_dimensions.hpp>
#include <rj_common/game_settings.hpp>
#include <rj_common/network.hpp>
#include <rj_protos/vision/ssl_vision_wrapper.pb.h>
#include <rj_referee_msgs/msg/game_settings.hpp>
#include <rj_vision_msgs/msg/detection_frame.hpp>
#include <rj_vision_msgs/msg/field_dimensions.hpp>
#include <rj_vision_msgs/msg/raw_protobuf.hpp>
#include <rj_vision_msgs/srv/set_field_dimensions.hpp>

#include "rj_vision_receiver/concurrent_queue.hpp"
#include "rj_vision_receiver/stamped_wrapper_packet.hpp"
#include "rj_vision_receiver/vision_conversions.hpp"

namespace vision_receiver {
using RawProtobufMsg = rj_vision_msgs::msg::RawProtobuf;
using DetectionFrameMsg = rj_vision_msgs::msg::DetectionFrame;
using DetectionBallMsg = rj_vision_msgs::msg::DetectionBall;
using DetectionRobotMsg = rj_vision_msgs::msg::DetectionRobot;
using SetFieldDimensionsSrv = rj_vision_msgs::srv::SetFieldDimensions;
using SetFieldDimensionsReq = SetFieldDimensionsSrv::Request;

/**
 * @brief Receives vision packets over UDP and places them in a buffer until
 * they are read.
 *
 * @details When start() is called, a new thread is spawned that listens on a
 * UDP port for packets. If sim = true, it tries both simulator ports until one
 * works. Otherwise, it connects to the port specified in the constructor.
 *
 * Whenever a new packet comes in (encoded as Google Protobuf), it is parsed
 * into an SSL_WrapperPacket and placed onto the circular buffer @_packets.
 * They remain there until they are retrieved with get_packets().
 */
class VisionReceiver : public rclcpp::Node {
public:
    static constexpr std::chrono::milliseconds kTimeout{100};

    VisionReceiver();

    void set_port(const std::string& interface, int port);

private:
    void start_receive();
    void receive_packet(const boost::system::error_code& error,
                       std::size_t num_bytes);

    /**
     * @brief Handles the network packets for vision.
     */
    void receive_thread();

    /**
     * @brief Consumes the raw vision packets, converts them to ROS messages
     * and publishes them.
     */
    void publish_thread();

    /**
     * @brief Given the current config on which half we are enabling vision on,
     * return whether the x coordinate lies in an enabled half. Used to
     * determine whether to remove irrelevant robots (ie. a different team
     * practicing on the other half) or not.
     * @param defend_plus_x Whether we are defending x>0.
     * @param x The x coordinate.
     * @return Whether the x coordinate lies in an enabled half.
     */
    [[nodiscard]] bool in_used_half(bool defend_plus_x, double x) const;

    /**
     * @brief Process new packets
     *
     * Publishes the raw packet. If the packet has geometry info, publish that.
     * If it has detection information, also publish that.
     */
    void process_one_packet();

    /**
     * @brief Converts from the janky floating point time that is used in
     * SSL_DetectionFrame to a proper time that uses integers.
     * @param time_since_epoch_s Floating point time
     * @return rclcpp::Time
     */
    static rclcpp::Time to_ros_time(double time_since_epoch_s);

    /**
     * @brief "Syncs" up the timestamp of the proto (because the computer clock
     * isn't necessarily synchronized with the vision computer's clock) by
     * assuming that the vision packet was sent when we received it with 0
     * latency.
     * @param frame
     * @param receive_time The time we received the message on this computer.
     */
    static void sync_detection_timestamp(DetectionFrameMsg* frame,
                                       const rclcpp::Time& receive_time);

    void update_geometry_packet(const SSL_GeometryFieldSize& field_size);

    bool wait_until_connected();

    void update_field_dimensions(const FieldDimensions& msg);

    /**
     * @brief Converts from a SSL_WrapperPacket to a DetectionFrameMsg,
     * respecting the "exclude half" config as well as performing timestamp
     * synchronization.
     * @param frame
     * @param received_time Time that this packet was received.
     * @return
     */
    [[nodiscard]] DetectionFrameMsg construct_ros_msg(
        const SSL_DetectionFrame& frame,
        const rclcpp::Time& received_time) const;

    int port_;

    std::vector<uint8_t> recv_buffer_{};

    boost::asio::io_service io_context_;
    boost::asio::ip::udp::socket socket_;
    boost::asio::ip::udp::endpoint sender_endpoint_;
    std::thread network_thread_;
    std::thread publish_thread_;

    vision_receiver::ConcurrentQueue<StampedSSLWrapperPacket::UniquePtr> packets_;

    rclcpp::Publisher<SSL_WrapperPacket>::SharedPtr raw_packet_pub_;
    rclcpp::Publisher<DetectionFrameMsg>::SharedPtr detection_frame_pub_;

    GameSettings::Msg game_settings_{};
    bool has_game_settings_ = false;
    rclcpp::Subscription<GameSettings::Msg>::SharedPtr game_settings_sub_;

    FieldDimensions::Msg field_dimensions_{};
    bool has_field_dimensions_ = false;
    rclcpp::Subscription<FieldDimensions::Msg>::SharedPtr field_dimensions_sub_;
    rclcpp::Client<SetFieldDimensionsSrv>::SharedPtr field_dimensions_client_;

    int param_port_;
    std::string param_vision_interface_;
};
}  // namespace vision_receiver
