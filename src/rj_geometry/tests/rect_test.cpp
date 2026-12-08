#include <cmath>

#include <gtest/gtest.h>

#include <rj_geometry/rect.hpp>
#include <rj_geometry/segment.hpp>
#include <rj_geometry/ssl_robot_constants.hpp>

namespace rj_geometry {

static Rect example(Point(0, 0), Point(2, 1));
static Rect intersect_example(Point(-1, 1), Point(1, 2));
static Rect null_example(Point(0, 0), Point(0, 0));

TEST(Rect, hit_by_robot) {
    // hit_by_robot() is the rectangle grown by one robot radius, including the boundary.
    EXPECT_FALSE(example.hit_by_robot(Point(10, 10)));
    EXPECT_TRUE(example.hit_by_robot(Point(0, 0.5)));
    EXPECT_TRUE(example.hit_by_robot(Point(0, 0)));
    EXPECT_TRUE(example.hit_by_robot(Point(2, 1)));
    EXPECT_TRUE(example.hit_by_robot(Point(0, 1)));
    EXPECT_TRUE(example.hit_by_robot(Point(2, 0)));
    EXPECT_TRUE(example.hit_by_robot(Point(0.5, example.maxy() + kRobotRadius - 0.01)));
    EXPECT_TRUE(example.hit_by_robot(Point(1, -0.09)));
    EXPECT_FALSE(example.hit_by_robot(Point(1, -0.091)));

    // hit_by_robot() is near_point with one robot radius of clearance.
    EXPECT_TRUE(example.near_point(Point(0.5, example.maxy() + kRobotRadius - 0.01), kRobotRadius));
    EXPECT_TRUE(example.near_point(Point(1, -0.09), kRobotRadius));
    EXPECT_FALSE(example.near_point(Point(1, -0.091), kRobotRadius));

    // degenerate case
    EXPECT_TRUE(null_example.hit_by_robot(Point(0, 0)));
    EXPECT_TRUE(null_example.hit_by_robot(Point(0, 0.09)));
    EXPECT_FALSE(null_example.hit_by_robot(Point(0, 0.091)));
    EXPECT_FALSE(null_example.hit_by_robot(Point(1, 1)));
    EXPECT_TRUE(null_example.near_point(Point(0, 0.09), kRobotRadius));
    EXPECT_FALSE(null_example.near_point(Point(0, 0.091), kRobotRadius));
}

TEST(Rect, hit_by_robot_path) {
    // A path running parallel to the bottom edge, one robot radius away, grazes it.
    EXPECT_TRUE(example.hit_by_robot_path(Segment(Point(-1, -0.09), Point(3, -0.09))));
    EXPECT_FALSE(example.hit_by_robot_path(Segment(Point(-1, -0.091), Point(3, -0.091))));
    // Crossing the rect is a hit; a path well clear of it is not.
    EXPECT_TRUE(example.hit_by_robot_path(Segment(Point(-1, 0.5), Point(3, 0.5))));
    EXPECT_FALSE(example.hit_by_robot_path(Segment(Point(-1, 5), Point(3, 5))));
}

TEST(Rect, near_point) {
    // Exactly at the clearance counts as near. These values are exact in binary.
    EXPECT_TRUE(example.near_point(Point(1, -0.5), 0.5));
    EXPECT_FALSE(example.near_point(Point(1, -0.5), 0.25));
    EXPECT_TRUE(example.near_point(Point(1, 0.5), 0));  // Inside
}

TEST(Rect, near_segment) {
    // example is the axis-aligned rectangle with corners (0, 0) and (2, 1).

    // Parallel to the top edge, 1 above it, then 0.25 above it.
    EXPECT_FALSE(example.near_segment(Segment(Point(-1, 2), Point(3, 2)), 0.5));
    EXPECT_TRUE(example.near_segment(Segment(Point(-1, 1.25), Point(3, 1.25)), 0.5));

    // Diagonal past the (2, 1) corner, 0.3 from it, with both endpoints far away.
    const double c = 3 + 0.3 * std::sqrt(2.0);  // The segment lies on x + y = c
    const Segment past_corner(Point(-3, c + 3), Point(6, c - 6));
    EXPECT_FALSE(example.intersects_segment(past_corner));
    EXPECT_TRUE(example.near_segment(past_corner, 0.5));
    EXPECT_FALSE(example.near_segment(past_corner, 0.2));

    // Crossing, and entirely inside.
    EXPECT_TRUE(example.near_segment(Segment(Point(-1, 0.5), Point(3, 0.5)), 0));
    EXPECT_TRUE(example.near_segment(Segment(Point(0.5, 0.5), Point(1.5, 0.5)), 0));

    // A degenerate rectangle is the single point (0, 0).
    EXPECT_TRUE(null_example.near_segment(Segment(Point(-1, 0.05), Point(1, 0.05)), 0.1));
    EXPECT_FALSE(null_example.near_segment(Segment(Point(-1, 0.5), Point(1, 0.5)), 0.1));
}

TEST(Rect, contains_point) {
    EXPECT_TRUE(example.contains_point(Point(0, 0.5)));
    EXPECT_FALSE(example.contains_point(Point(-1, 01)));
}

TEST(Rect, intersects_segment) {
    // example is the axis-aligned rectangle with corners (0, 0) and (2, 1).

    // Misses the rectangle entirely.
    EXPECT_FALSE(example.intersects_segment(Segment(Point(3, 3), Point(4, 1))));
    EXPECT_FALSE(intersect_example.intersects_segment(Segment(Point(1, .1), Point(-1, 0))));

    // Crosses the interior, so both boundary crossings count.
    EXPECT_TRUE(example.intersects_segment(Segment(Point(-1, 0.5), Point(3, 0.5))));
    EXPECT_TRUE(intersect_example.intersects_segment(Segment(Point(-2, .5), Point(2, 2.5))));

    // Strictly inside. The filled rectangle overlaps the segment even though
    // the boundary walk reports no points.
    const Segment interior(Point(0.25, 0.25), Point(1.5, 0.5));
    EXPECT_TRUE(example.intersects_segment(interior));
    EXPECT_TRUE(example.get_segment_intersections(interior).empty());

    // One endpoint inside and one outside.
    EXPECT_TRUE(example.intersects_segment(Segment(Point(1, 0.5), Point(5, 0.5))));

    // Endpoint on the boundary, with the rest of the segment outside.
    EXPECT_TRUE(example.intersects_segment(Segment(Point(2, 0.5), Point(4, 0.5))));

    // Passes through a single corner and otherwise stays outside.
    EXPECT_TRUE(example.intersects_segment(Segment(Point(-1, 1), Point(1, -1))));

    // Overlaps an edge for a positive length.
    EXPECT_TRUE(example.intersects_segment(Segment(Point(-1, 0), Point(3, 0))));

    // A degenerate rectangle is the single point (0, 0).
    EXPECT_TRUE(null_example.intersects_segment(Segment(Point(1, 0), Point(-1, 0))));
    EXPECT_FALSE(null_example.intersects_segment(Segment(Point(1, .1), Point(-1, 0))));
}

TEST(Rect, SegmentIntersectionsOnBoundary) {
    std::vector<Point> points =
        intersect_example.get_segment_intersections(Segment(Point(-2, .5), Point(2, 2.5)));
    ASSERT_EQ(points.size(), 2u);
    EXPECT_TRUE(points[0] == Point(-1, 1) || points[0] == Point(1, 2));
    EXPECT_TRUE(points[1] == Point(-1, 1) || points[1] == Point(1, 2));

    // Collinear with the bottom edge: report both ends of the overlap.
    points = intersect_example.get_segment_intersections(Segment(Point(-2, 1), Point(2, 1)));
    ASSERT_EQ(points.size(), 2u);
    EXPECT_TRUE(points[0] == Point(-1, 1) || points[0] == Point(1, 1));
    EXPECT_TRUE(points[1] == Point(-1, 1) || points[1] == Point(1, 1));
}

}  // namespace rj_geometry
