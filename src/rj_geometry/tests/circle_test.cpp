#include <vector>

#include <gtest/gtest.h>

#include "rj_geometry/circle.hpp"
#include "rj_geometry/point.hpp"
#include "rj_geometry/segment.hpp"

namespace rj_geometry::Testing {

TEST(Circle, ContainsPt) {
    Circle c({0, 0}, 1);

    EXPECT_TRUE(c.contains_point({0.4, 0.4}));
    EXPECT_TRUE(c.contains_point({1, 0}));  // On the boundary
    EXPECT_FALSE(c.contains_point({1.4, 0}));
}

TEST(Circle, NearPoint) {
    Circle c({0, 0}, 1);

    EXPECT_TRUE(c.near_point({0.5, 0}, 1));
    EXPECT_TRUE(c.near_point({1.5, 0}, 1));
    EXPECT_TRUE(c.near_point({2, 0}, 1));  // Exactly at the clearance
    EXPECT_FALSE(c.near_point({2.5, 0}, 1));
}

TEST(Circle, NearSegment) {
    Circle c({0, 0}, 1);

    // Vertical segment 2 away from the center, 1 away from the boundary.
    const Segment side({2, -1}, {2, 1});
    EXPECT_TRUE(c.near_segment(side, 1.5));
    EXPECT_TRUE(c.near_segment(side, 1));  // Exactly at the clearance
    EXPECT_FALSE(c.near_segment(side, 0.5));

    // Passes over the top of the circle, 0.5 from the boundary.
    const Segment over({-3, 1.5}, {3, 1.5});
    EXPECT_TRUE(c.near_segment(over, 0.6));
    EXPECT_FALSE(c.near_segment(over, 0.4));

    // Crosses the circle.
    EXPECT_TRUE(c.near_segment(Segment({-2, 0}, {2, 0}), 0));
}

TEST(Circle, SegmentIntersection) {
    Circle c({0, 0}, 1);

    EXPECT_TRUE(c.intersects_segment(Segment({-2, 0}, {2, 0})));
    EXPECT_TRUE(c.intersects_segment(Segment({0, 0}, {0.2, 0})));
    EXPECT_FALSE(c.intersects_segment(Segment({2, -1}, {2, 1})));

    // Crosses twice.
    const std::vector<Point> hits = c.get_segment_intersections(Segment({-2, 0}, {2, 0}));
    ASSERT_EQ(hits.size(), 2u);
    EXPECT_TRUE(Point::nearly_equals(hits[0], Point(-1, 0)));
    EXPECT_TRUE(Point::nearly_equals(hits[1], Point(1, 0)));

    // Tangent.
    const std::vector<Point> tangent = c.get_segment_intersections(Segment({1, -2}, {1, 2}));
    ASSERT_EQ(tangent.size(), 1u);
    EXPECT_TRUE(Point::nearly_equals(tangent[0], Point(1, 0)));

    // Entirely inside: the filled circle meets it, but it crosses no boundary.
    const Segment inside({-0.5, 0}, {0.5, 0});
    EXPECT_TRUE(c.intersects_segment(inside));
    EXPECT_TRUE(c.get_segment_intersections(inside).empty());

    // One endpoint inside: a single crossing.
    const std::vector<Point> exit = c.get_segment_intersections(Segment({0, 0}, {2, 0}));
    ASSERT_EQ(exit.size(), 1u);
    EXPECT_TRUE(Point::nearly_equals(exit[0], Point(1, 0)));

    // The line through the segment crosses the circle, but the segment stops short.
    const Segment short_of({2, 0}, {3, 0});
    EXPECT_FALSE(c.intersects_segment(short_of));
    EXPECT_TRUE(c.get_segment_intersections(short_of).empty());

    // Degenerate segment on the boundary.
    const Segment on_boundary({0, 1}, {0, 1});
    EXPECT_TRUE(c.intersects_segment(on_boundary));
    EXPECT_EQ(c.get_segment_intersections(on_boundary).size(), 1u);
}

}  // namespace rj_geometry::Testing
