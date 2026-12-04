#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <boost/asio.hpp>
#include <rclcpp/rclcpp.hpp>

#include <rj_config_client/config_client.hpp>
#include <rj_protos/vision/ssl_vision_wrapper.pb.h>
#include <rj_vision_filter/field_dimensions.hpp>
#include <rj_vision_msgs/msg/detection_frame.hpp>

#include "rj_vision_receiver/concurrent_queue.hpp"
#include "rj_vision_receiver/stamped_wrapper_packet.hpp"
#include "rj_vision_receiver/vision_conversions.hpp"

namespace vision_receiver {

/*
 * The multicast address we expect shared vision packets to come from, given by the league.
 * VisionReceiver joins this multicast group and listens for packets from it.
 */
static const std::string kSharedVisionSourceAddress = "224.5.23.2";
using DetectionFrameMsg = rj_vision_msgs::msg::DetectionFrame;
using DetectionBallMsg = rj_vision_msgs::msg::DetectionBall;
using DetectionRobotMsg = rj_vision_msgs::msg::DetectionRobot;

/**
 * @brief Receives SSL-Vision packets over UDP multicast and republishes them
 * as ROS messages.
 *
 * @details The constructor joins kSharedVisionSourceAddress on the "port"
 * parameter (10006 for real vision, 10020 for the ER-Force simulator) and
 * starts two threads. The network thread parses each packet, stamps it with
 * its receive time and pushes it onto @c packets_. The publish thread pops
 * packets, publishes detections on kDetectionFrameTopic and sends any field
 * geometry to the config server.
 */
class VisionReceiver : public rclcpp::Node {
public:
    static constexpr std::chrono::milliseconds kTimeout{100};

    /**
     * @brief Opens the vision socket and starts the network and publish
     * threads.
     * @throw std::runtime_error if the socket cannot bind to the port.
     */
    VisionReceiver();

private:
    /**
     * @brief Opens the socket, joins the vision multicast group on the
     * default network interface and binds to @p port.
     * @param port The UDP port to listen on.
     * @throw std::runtime_error if the bind fails.
     */
    void open_socket(int port);

    void start_receive();
    void receive_packet(const boost::system::error_code& error, std::size_t num_bytes);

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
     * @brief Process one packet from the queue, waiting up to kTimeout for it.
     *
     * If the packet has geometry info, send it to the config server. If it has
     * detection information, publish that.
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
    [[nodiscard]] static std::optional<FieldDimensions> parse_field_dimensions(
        const SSL_GeometryFieldSize& field_size, float border);

    /**
     * @brief Sends the field geometry to the config server if it differs from
     * the last geometry sent.
     * @param field_size The geometry from SSL-Vision.
     */
    void update_field_dimensions(const SSL_GeometryFieldSize& field_size);

    /**
     * @brief Converts from a SSL_DetectionFrame to a DetectionFrameMsg,
     * respecting the "exclude half" config.
     * @param frame
     * @param received_time Time that this packet was received.
     * @return
     */
    [[nodiscard]] DetectionFrameMsg construct_ros_msg(const SSL_DetectionFrame& frame,
                                                      const rclcpp::Time& received_time) const;

    config_client::ConfigClient config_;

    std::vector<uint8_t> recv_buffer_{};

    boost::asio::io_context io_context_;
    boost::asio::ip::udp::socket socket_;
    boost::asio::ip::udp::endpoint sender_endpoint_;
    std::thread network_thread_;
    std::thread publish_thread_;

    vision_receiver::ConcurrentQueue<StampedSSLWrapperPacket::UniquePtr> packets_;

    rclcpp::Publisher<DetectionFrameMsg>::SharedPtr detection_frame_pub_;

    // The last field dimensions sent to the config server, so unchanged
    // geometry is not re-sent on every packet.
    std::optional<FieldDimensions::Msg> last_field_dimensions_;
};
}  // namespace vision_receiver
