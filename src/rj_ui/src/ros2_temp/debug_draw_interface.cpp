#include "rj_ui/ros2_temp/debug_draw_interface.hpp"

namespace ros2_temp {

constexpr size_t kDebugDrawQueueSize = 50;

DebugDrawInterface::DebugDrawInterface(Context* context, rclcpp::Executor* executor)
    : context_(context) {
    node_ = std::make_shared<rclcpp::Node>("_debug_draw_interface");
    debug_draw_sub_ = node_->create_subscription<rj_drawing_msgs::msg::DebugDraw>(
        viz::topics::kDebugDrawTopic, rclcpp::QoS(kDebugDrawQueueSize),
        [this](rj_drawing_msgs::msg::DebugDraw::SharedPtr debug_draw) {  // NOLINT
            latest_[debug_draw->layer] = debug_draw;
        });

    executor->add_node(node_);
}

void DebugDrawInterface::run() {
    const auto& color_to_qt = [](const rj_drawing_msgs::msg::DrawColor& color) {
        return QColor::fromRgb(color.r, color.g, color.b, color.a);
    };

    for (const auto& [layer, debug_draw] : latest_) {
        for (const auto& shapes : debug_draw->shapes) {
            std::vector<std::shared_ptr<rj_geometry::Shape>> shape_set;
            rclcpp::TypeAdapter<std::vector<std::shared_ptr<rj_geometry::Shape>>,
                                rj_geometry_msgs::msg::ShapeSet>::convert_to_custom(shapes.shapes,
                                                                                    shape_set);
            context_->debug_drawer.draw_shape_set(shape_set, color_to_qt(shapes.color),
                                                  QString::fromStdString(layer));
        }
        for (const auto& segment : debug_draw->segments) {
            rj_geometry::Segment segment_shape({}, {});
            rclcpp::TypeAdapter<rj_geometry::Segment,
                                rj_geometry_msgs::msg::Segment>::convert_to_custom(segment.segment,
                                                                                   segment_shape);
            context_->debug_drawer.draw_segment(segment_shape, color_to_qt(segment.color),
                                                QString::fromStdString(layer));
        }
        for (const auto& path : debug_draw->paths) {
            DebugRobotPath& debug_path = context_->debug_drawer.add_debug_path();
            debug_path.layer =
                context_->debug_drawer.find_debug_layer(QString::fromStdString(layer));
            for (const auto& point : path.points) {
                DebugRobotPath::DebugRobotPathPoint& new_point = debug_path.points.emplace_back();
                new_point.pos = rj_geometry::Point(point.x, point.y);
            }
        }
        for (const auto& text : debug_draw->debug_text) {
            rj_geometry::Point position;
            rclcpp::TypeAdapter<rj_geometry::Point,
                                rj_geometry_msgs::msg::Point>::convert_to_custom(text.position,
                                                                                 position);
            context_->debug_drawer.draw_text(QString::fromStdString(text.text), position,
                                             color_to_qt(text.color),
                                             QString::fromStdString(layer));
        }
    }
}

}  // namespace ros2_temp