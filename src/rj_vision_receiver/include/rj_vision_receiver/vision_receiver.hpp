#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <boost/asio.hpp>
#include <rclcpp/rclcpp.hpp>

#include <rj_config_client/config_client.hpp>
#include <rj_protos/vision/ssl_vision_wrapper.pb.h>
#include <rj_vision_filter/field_dimensions.hpp>
#include <rj_vision_msgs/msg/detection_frame.hpp>

#include "rj_vision_receiver/vision_parsing.hpp"

namespace vision_receiver {

/*
 * The multicast address we expect shared vision packets to come from, given by the league.
 * VisionReceiver joins this multicast group and listens for packets from it.
 */
static const std::string kSharedVisionSourceAddress = "224.5.23.2";

/**
 * @brief Receives SSL-Vision packets over UDP multicast and republishes them
 * as ROS messages.
 *
 * @details The constructor joins kSharedVisionSourceAddress on the "port"
 * parameter (10006 for real vision, 10020 for the ER-Force simulator) and
 * starts a network thread. Once the config server is connected, that thread
 * parses each packet as it arrives, publishes its detections on
 * kDetectionFrameTopic and sends any field geometry to the config server.
 */
class VisionReceiver : public rclcpp::Node {
public:
    static constexpr std::chrono::milliseconds kTimeout{100};

    /**
     * @brief Opens the vision socket and starts the network thread.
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

    /**
     * @brief Parses one received packet. If it has geometry info, send it to
     * the config server. If it has detection information, publish that.
     * @param error The receive error, if any.
     * @param num_bytes The size of the packet in @c recv_buffer_.
     */
    void receive_packet(const boost::system::error_code& error, std::size_t num_bytes);

    /**
     * @brief Waits for the config server, then runs the network callbacks
     * until shutdown.
     */
    void receive_thread();

    /**
     * @brief Sends the field geometry to the config server if it differs from
     * the last geometry sent.
     * @param field_size The geometry from SSL-Vision.
     */
    void update_field_dimensions(const SSL_GeometryFieldSize& field_size);

    config_client::ConfigClient config_;

    std::vector<uint8_t> recv_buffer_{};

    boost::asio::io_context io_context_;
    boost::asio::ip::udp::socket socket_;
    boost::asio::ip::udp::endpoint sender_endpoint_;
    std::thread network_thread_;

    rclcpp::Publisher<DetectionFrameMsg>::SharedPtr detection_frame_pub_;

    // The last field dimensions sent to the config server, so unchanged
    // geometry is not re-sent on every packet.
    std::optional<FieldDimensions::Msg> last_field_dimensions_;
};
}  // namespace vision_receiver
