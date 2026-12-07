#include "rj_geometry/stadium_shape.hpp"

#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "rj_geometry/point.hpp"
#include "rj_geometry/segment.hpp"

using namespace rj_geometry;

namespace {

bool contains_near(const std::vector<Point>& points, const Point& expected) {
    for (const Point& p : points) {
        if (Point::nearly_equals(p, expected, 1e-4)) {
            return true;
        }
    }
    return false;
}

}  // namespace

// Axis from (0, 0) to (2, 0) with radius 1: endcaps centered on the axis ends, body
// spanning x in [0, 2] and y in [-1, 1], overall x in [-1, 3].

TEST(StadiumShape, ContainsPoint) {
    const StadiumShape s(Point(0, 0), Point(2, 0), 1);

    EXPECT_TRUE(s.contains_point({1, 0}));       // Center
    EXPECT_TRUE(s.contains_point({1, 1}));       // On a long side
    EXPECT_TRUE(s.contains_point({-0.5, 0.5}));  // In an endcap, beyond the axis
    // Corner of the bounding box: inside if the ends were square, outside the rounded end.
    EXPECT_FALSE(s.contains_point({-0.9, 0.9}));
    EXPECT_FALSE(s.contains_point({1, 1.1}));
}

TEST(StadiumShape, NearPoint) {
    const StadiumShape s(Point(0, 0), Point(2, 0), 1);

    EXPECT_TRUE(s.near_point({-1.2, 0}, 0.25));  // Beyond an endcap
    EXPECT_FALSE(s.near_point({-1.2, 0}, 0.1));
    EXPECT_TRUE(s.near_point({1, 1.2}, 0.25));  // Beside the body
    EXPECT_FALSE(s.near_point({1, 1.2}, 0.1));
}

TEST(StadiumShape, NearSegment) {
    const StadiumShape s(Point(0, 0), Point(2, 0), 1);

    // Runs alongside the full length, 0.2 from the body and the endcaps' tops.
    const Segment alongside({-1, 1.2}, {3, 1.2});
    EXPECT_TRUE(s.near_segment(alongside, 0.25));
    EXPECT_FALSE(s.near_segment(alongside, 0.1));
}

TEST(StadiumShape, IntersectsSegment) {
    const StadiumShape s(Point(0, 0), Point(2, 0), 1);

    EXPECT_TRUE(s.intersects_segment(Segment({1, -3}, {1, 3})));
    EXPECT_TRUE(s.intersects_segment(Segment({0.5, 0}, {1.5, 0})));  // Inside
    EXPECT_FALSE(s.intersects_segment(Segment({-3, 1.5}, {5, 1.5})));
    // Cuts across the corner of the bounding box, missing the rounded end.
    EXPECT_FALSE(s.intersects_segment(Segment({-1.5, 0.5}, {-0.5, 1.5})));
}

TEST(StadiumShape, GetSegmentIntersections) {
    const StadiumShape s(Point(0, 0), Point(2, 0), 1);

    // Along the axis: only the far ends of the endcaps, not the seams inside.
    std::vector<Point> points = s.get_segment_intersections(Segment({-3, 0}, {5, 0}));
    ASSERT_EQ(points.size(), 2u);
    EXPECT_TRUE(contains_near(points, Point(-1, 0)));
    EXPECT_TRUE(contains_near(points, Point(3, 0)));

    // Across the body: the two long sides. The endcaps' tangent points are inside.
    points = s.get_segment_intersections(Segment({1, -3}, {1, 3}));
    ASSERT_EQ(points.size(), 2u);
    EXPECT_TRUE(contains_near(points, Point(1, -1)));
    EXPECT_TRUE(contains_near(points, Point(1, 1)));

    // From inside to outside: one crossing.
    points = s.get_segment_intersections(Segment({1, 0}, {1, 3}));
    ASSERT_EQ(points.size(), 1u);
    EXPECT_TRUE(contains_near(points, Point(1, 1)));

    // Along a long side: the body edge and both endcaps' tangent points agree on its ends.
    points = s.get_segment_intersections(Segment({-3, 1}, {5, 1}));
    ASSERT_EQ(points.size(), 2u);
    EXPECT_TRUE(contains_near(points, Point(0, 1)));
    EXPECT_TRUE(contains_near(points, Point(2, 1)));
}

TEST(StadiumShape, Diagonal) {
    // Axis from (0, 0) to (3, 4): length 5, unit direction (0.6, 0.8), normal (0.8, -0.6).
    const StadiumShape s(Point(0, 0), Point(3, 4), 1);
    const Point center(1.5, 2);
    const Point dir(0.6, 0.8);
    const Point normal(0.8, -0.6);

    EXPECT_TRUE(s.contains_point(center));
    EXPECT_TRUE(s.contains_point(Point(3, 4) + dir * 0.6));                  // In the far endcap
    EXPECT_FALSE(s.contains_point(Point(3, 4) + dir * 0.9 + normal * 0.9));  // Rounded corner
    EXPECT_FALSE(s.contains_point(center + normal * 1.1));

    // Perpendicular through the center: crosses the two long sides.
    const std::vector<Point> points =
        s.get_segment_intersections(Segment(center + normal * 2, center - normal * 2));
    ASSERT_EQ(points.size(), 2u);
    EXPECT_TRUE(contains_near(points, center + normal));
    EXPECT_TRUE(contains_near(points, center - normal));
}

TEST(StadiumShape, Pad) {
    StadiumShape s(Point(0, 0), Point(2, 0), 1);
    const Point beside_body(1, 1.25);
    const Point beyond_cap(-1.25, 0);
    EXPECT_FALSE(s.contains_point(beside_body));
    EXPECT_FALSE(s.contains_point(beyond_cap));

    s.pad(0.5);
    EXPECT_TRUE(s.contains_point(beside_body));
    EXPECT_TRUE(s.contains_point(beyond_cap));
    EXPECT_FALSE(s.contains_point({1, 1.6}));
    EXPECT_FALSE(s.contains_point({-1.6, 0}));
}
