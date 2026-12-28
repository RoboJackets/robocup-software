#include <string>

#include <gtest/gtest.h>

#include <rj_vision_receiver/vision_parsing.hpp>

namespace vision_receiver {
namespace {
constexpr int64_t kNsPerS = 1'000'000'000;

config_client::GameSettingsMsg make_settings(bool defend_plus_x, bool use_our_half,
                                             bool use_their_half) {
    config_client::GameSettingsMsg settings;
    settings.defend_plus_x = defend_plus_x;
    settings.use_our_half = use_our_half;
    settings.use_their_half = use_their_half;
    return settings;
}

void add_line(SSL_GeometryFieldSize* field, const std::string& name, float x1, float y1, float x2,
              float y2, float thickness = 10) {
    SSL_FieldLineSegment* line = field->add_field_lines();
    line->set_name(name);
    line->mutable_p1()->set_x(x1);
    line->mutable_p1()->set_y(y1);
    line->mutable_p2()->set_x(x2);
    line->mutable_p2()->set_y(y2);
    line->set_thickness(thickness);
}

void add_center_circle(SSL_GeometryFieldSize* field, const std::string& name = "CenterCircle") {
    SSL_FieldCircularArc* arc = field->add_field_arcs();
    arc->set_name(name);
    arc->mutable_center()->set_x(0);
    arc->mutable_center()->set_y(0);
    arc->set_radius(500);
    arc->set_a1(0);
    arc->set_a2(6.28f);
    arc->set_thickness(10);
}

/**
 * @brief A Division B field in millimeters, with one plain field line and a
 * center circle but no penalty area information.
 */
SSL_GeometryFieldSize make_division_b_field() {
    SSL_GeometryFieldSize field;
    field.set_field_length(9000);
    field.set_field_width(6000);
    field.set_goal_width(1000);
    field.set_goal_depth(180);
    field.set_boundary_width(300);
    add_line(&field, "TopTouchLine", -4500, 3000, 4500, 3000);
    add_center_circle(&field);
    return field;
}

int64_t ns(const builtin_interfaces::msg::Time& time) { return rclcpp::Time{time}.nanoseconds(); }
}  // namespace

TEST(ToRosTime, SplitsSecondsAndNanoseconds) {
    const rclcpp::Time time = to_ros_time(12.25);
    EXPECT_EQ(time.nanoseconds(), 12 * kNsPerS + kNsPerS / 4);
    EXPECT_EQ(time.get_clock_type(), RCL_ROS_TIME);
}

TEST(ToRosTime, NegativeTimeIsZero) { EXPECT_EQ(to_ros_time(-3.5).nanoseconds(), 0); }

TEST(SyncDetectionTimestamp, ShiftsCaptureByClockOffset) {
    DetectionFrameMsg frame;
    frame.t_capture = to_ros_time(9.75);
    frame.t_sent = to_ros_time(10.0);

    sync_detection_timestamp(&frame, to_ros_time(100.0));

    // Sent is assumed to equal received, and capture keeps its 0.25 s lead.
    EXPECT_EQ(ns(frame.t_sent), 100 * kNsPerS);
    EXPECT_EQ(ns(frame.t_capture), 100 * kNsPerS - kNsPerS / 4);
}

TEST(InUsedHalf, DefendingPlusXOurHalfIsPositive) {
    const auto settings = make_settings(true, true, false);
    EXPECT_TRUE(in_used_half(settings, 1000));
    EXPECT_FALSE(in_used_half(settings, -1000));
}

TEST(InUsedHalf, DefendingMinusXOurHalfIsNegative) {
    const auto settings = make_settings(false, true, false);
    EXPECT_TRUE(in_used_half(settings, -1000));
    EXPECT_FALSE(in_used_half(settings, 1000));
}

TEST(InUsedHalf, TheirHalfOnly) {
    const auto settings = make_settings(true, false, true);
    EXPECT_FALSE(in_used_half(settings, 1000));
    EXPECT_TRUE(in_used_half(settings, -1000));
}

TEST(InUsedHalf, BothHalvesKeepEverything) {
    const auto settings = make_settings(true, true, true);
    EXPECT_TRUE(in_used_half(settings, 1000));
    EXPECT_TRUE(in_used_half(settings, -1000));
}

TEST(InUsedHalf, NoHalvesDropEverything) {
    const auto settings = make_settings(true, false, false);
    EXPECT_FALSE(in_used_half(settings, 1000));
    EXPECT_FALSE(in_used_half(settings, -1000));
}

TEST(InUsedHalf, CenterLineCountsAsTheirHalf) {
    EXPECT_FALSE(in_used_half(make_settings(true, true, false), 0));
    EXPECT_TRUE(in_used_half(make_settings(true, false, true), 0));
}

TEST(ConstructDetectionFrame, CopiesMetadataAndFiltersByHalf) {
    SSL_DetectionFrame frame;
    frame.set_frame_number(42);
    frame.set_t_capture(5.5);
    frame.set_t_sent(6.0);
    frame.set_camera_id(3);

    SSL_DetectionBall* ball = frame.add_balls();
    ball->set_confidence(0.9f);
    ball->set_x(1500);
    ball->set_y(-200);
    ball->set_pixel_x(10);
    ball->set_pixel_y(20);

    for (const float x : {2000.0f, -2000.0f}) {
        for (auto* robot : {frame.add_robots_blue(), frame.add_robots_yellow()}) {
            robot->set_confidence(1.0f);
            robot->set_robot_id(x > 0 ? 1 : 2);
            robot->set_x(x);
            robot->set_y(100);
            robot->set_orientation(0.5f);
            robot->set_pixel_x(0);
            robot->set_pixel_y(0);
        }
    }

    const rclcpp::Time received = to_ros_time(50.0);
    const DetectionFrameMsg msg =
        construct_detection_frame(frame, received, make_settings(true, true, false));

    EXPECT_EQ(msg.frame_number, 42u);
    EXPECT_EQ(msg.camera_id, 3u);
    EXPECT_EQ(ns(msg.t_capture), 5 * kNsPerS + kNsPerS / 2);
    EXPECT_EQ(ns(msg.t_sent), 6 * kNsPerS);
    EXPECT_EQ(ns(msg.t_received), 50 * kNsPerS);

    ASSERT_EQ(msg.balls.size(), 1u);
    EXPECT_FLOAT_EQ(msg.balls[0].x, 1500);
    EXPECT_FLOAT_EQ(msg.balls[0].y, -200);
    EXPECT_FLOAT_EQ(msg.balls[0].confidence, 0.9f);

    // Only the robots at x > 0 are on our half when defending +x.
    ASSERT_EQ(msg.robots_blue.size(), 1u);
    ASSERT_EQ(msg.robots_yellow.size(), 1u);
    EXPECT_EQ(msg.robots_blue[0].robot_id, 1u);
    EXPECT_EQ(msg.robots_yellow[0].robot_id, 1u);
    EXPECT_FLOAT_EQ(msg.robots_blue[0].orientation, 0.5f);
}

TEST(ParseFieldDimensions, NoFieldLinesIsRejected) {
    SSL_GeometryFieldSize field = make_division_b_field();
    field.clear_field_lines();
    EXPECT_FALSE(parse_field_dimensions(field, 0.3f).has_value());
}

TEST(ParseFieldDimensions, NoCenterCircleIsRejected) {
    SSL_GeometryFieldSize field = make_division_b_field();
    field.clear_field_arcs();
    EXPECT_FALSE(parse_field_dimensions(field, 0.3f).has_value());
}

TEST(ParseFieldDimensions, ZeroLineThicknessIsRejected) {
    SSL_GeometryFieldSize field = make_division_b_field();
    field.mutable_field_lines(0)->set_thickness(0);
    EXPECT_FALSE(parse_field_dimensions(field, 0.3f).has_value());
}

TEST(ParseFieldDimensions, ConvertsMillimetersToMeters) {
    SSL_GeometryFieldSize field = make_division_b_field();
    field.set_penalty_area_depth(1000);
    field.set_penalty_area_width(2000);

    const auto dims = parse_field_dimensions(field, 0.3f);
    ASSERT_TRUE(dims.has_value());
    EXPECT_FLOAT_EQ(dims->length(), 9.0f);
    EXPECT_FLOAT_EQ(dims->width(), 6.0f);
    EXPECT_FLOAT_EQ(dims->border(), 0.3f);
    EXPECT_FLOAT_EQ(dims->line_width(), 0.01f);
    EXPECT_FLOAT_EQ(dims->goal_width(), 1.0f);
    EXPECT_FLOAT_EQ(dims->goal_depth(), 0.18f);
    EXPECT_FLOAT_EQ(dims->floor_length(), 9.6f);
    EXPECT_FLOAT_EQ(dims->floor_width(), 6.6f);
}

TEST(ParseFieldDimensions, CenterCircleIncludesHalfLineWidth) {
    const auto dims = parse_field_dimensions(make_division_b_field(), 0.3f);
    ASSERT_TRUE(dims.has_value());
    EXPECT_FLOAT_EQ(dims->center_radius(), 0.505f);
    EXPECT_FLOAT_EQ(dims->center_diameter(), 2 * dims->center_radius());
}

TEST(ParseFieldDimensions, FindsCenterCircleByType) {
    SSL_GeometryFieldSize field = make_division_b_field();
    field.clear_field_arcs();
    add_center_circle(&field, "SomeOtherName");
    field.mutable_field_arcs(0)->set_type(CenterCircle);
    EXPECT_TRUE(parse_field_dimensions(field, 0.3f).has_value());
}

TEST(ParseFieldDimensions, PrefersPenaltyAreaFields) {
    SSL_GeometryFieldSize field = make_division_b_field();
    field.set_penalty_area_depth(1200);
    field.set_penalty_area_width(2400);
    // Lines that disagree with the fields should be ignored.
    add_line(&field, "RightPenaltyStretch", 3500, -1000, 3500, 1000);
    add_line(&field, "RightFieldRightPenaltyStretch", 4500, -1000, 3500, -1000);

    const auto dims = parse_field_dimensions(field, 0.3f);
    ASSERT_TRUE(dims.has_value());
    EXPECT_FLOAT_EQ(dims->penalty_short_dist(), 1.2f);
    EXPECT_FLOAT_EQ(dims->penalty_long_dist(), 2.4f);
    EXPECT_FLOAT_EQ(dims->goal_flat(), 2.4f);
}

TEST(ParseFieldDimensions, FallsBackToPenaltyLinesByName) {
    SSL_GeometryFieldSize field = make_division_b_field();
    add_line(&field, "RightPenaltyStretch", 3500, -1000, 3500, 1000);
    add_line(&field, "RightFieldRightPenaltyStretch", 4500, -1000, 3500, -1000);

    const auto dims = parse_field_dimensions(field, 0.3f);
    ASSERT_TRUE(dims.has_value());
    EXPECT_FLOAT_EQ(dims->penalty_short_dist(), 1.0f);
    EXPECT_FLOAT_EQ(dims->penalty_long_dist(), 2.0f);
    EXPECT_FLOAT_EQ(dims->goal_flat(), 2.0f);
}

TEST(ParseFieldDimensions, FallsBackToPenaltyLinesByType) {
    SSL_GeometryFieldSize field = make_division_b_field();
    add_line(&field, "a", 3500, -1100, 3500, 1100);
    field.mutable_field_lines(1)->set_type(RightPenaltyStretch);
    add_line(&field, "b", 4500, -1100, 3300, -1100);
    field.mutable_field_lines(2)->set_type(RightFieldRightPenaltyStretch);

    const auto dims = parse_field_dimensions(field, 0.3f);
    ASSERT_TRUE(dims.has_value());
    EXPECT_FLOAT_EQ(dims->penalty_short_dist(), 1.2f);
    EXPECT_FLOAT_EQ(dims->penalty_long_dist(), 2.2f);
}

// Regression test: goal_flat used to be divided by 1000 twice here.
TEST(ParseFieldDimensions, MissingPenaltyInfoUsesDefaultsInMeters) {
    const FieldDimensions defaults{};
    const auto dims = parse_field_dimensions(make_division_b_field(), 0.3f);
    ASSERT_TRUE(dims.has_value());
    EXPECT_FLOAT_EQ(dims->penalty_short_dist(), defaults.penalty_short_dist());
    EXPECT_FLOAT_EQ(dims->penalty_long_dist(), defaults.penalty_long_dist());
    EXPECT_FLOAT_EQ(dims->goal_flat(), defaults.goal_flat());
}
}  // namespace vision_receiver
