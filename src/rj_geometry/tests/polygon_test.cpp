#include "rj_geometry/polygon.hpp"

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

// Unit square, counterclockwise.
const Polygon kSquare({Point(0, 0), Point(1, 0), Point(1, 1), Point(0, 1)});
// Unit square, clockwise.
const Polygon kSquareCw({Point(0, 1), Point(1, 1), Point(1, 0), Point(0, 0)});
// L-shape: a 2x2 square with the top-right unit square (the notch) cut out.
const Polygon kL({Point(0, 0), Point(2, 0), Point(2, 1), Point(1, 1), Point(1, 2), Point(0, 2)});

}  // namespace

TEST(Polygon, ContainsPoint) {
    EXPECT_TRUE(kSquare.contains_point({0.5, 0.5}));
    EXPECT_FALSE(kSquare.contains_point({1.5, 0.5}));
    EXPECT_FALSE(kSquare.contains_point({-0.5, 0.5}));

    // Vertex order doesn't matter.
    EXPECT_TRUE(kSquareCw.contains_point({0.5, 0.5}));
    EXPECT_FALSE(kSquareCw.contains_point({1.5, 0.5}));

    // Concave: both arms are inside, the notch is not.
    EXPECT_TRUE(kL.contains_point({0.5, 1.5}));
    EXPECT_TRUE(kL.contains_point({1.5, 0.5}));
    EXPECT_FALSE(kL.contains_point({1.5, 1.5}));
}

TEST(Polygon, ContainsPointOnBoundary) {
    // Every edge, including the closing edge, and a vertex count as inside.
    for (const Polygon* poly : {&kSquare, &kSquareCw}) {
        EXPECT_TRUE(poly->contains_point({0.5, 0}));
        EXPECT_TRUE(poly->contains_point({1, 0.5}));
        EXPECT_TRUE(poly->contains_point({0.5, 1}));
        EXPECT_TRUE(poly->contains_point({0, 0.5}));
        EXPECT_TRUE(poly->contains_point({1, 1}));
    }
    // An edge of the notch.
    EXPECT_TRUE(kL.contains_point({1.5, 1}));
}

TEST(Polygon, NearPoint) {
    EXPECT_TRUE(kSquare.near_point({0.5, 0.5}, 0));      // Inside
    EXPECT_TRUE(kSquare.near_point({0.5, -0.2}, 0.25));  // Near an edge
    EXPECT_TRUE(kSquare.near_point({-0.2, 0.5}, 0.25));  // Near the closing edge
    EXPECT_TRUE(kSquare.near_point({1.1, 1.1}, 0.25));   // Near a vertex
    EXPECT_FALSE(kSquare.near_point({0.5, -0.3}, 0.25));
    EXPECT_FALSE(kSquare.near_point({3, 3}, 0.25));
}

TEST(Polygon, IntersectsSegment) {
    EXPECT_TRUE(kSquare.intersects_segment(Segment({-1, 0.5}, {2, 0.5})));       // Crosses
    EXPECT_TRUE(kSquare.intersects_segment(Segment({0.25, 0.5}, {0.75, 0.5})));  // Inside
    EXPECT_TRUE(kSquare.intersects_segment(Segment({0.5, 0.5}, {2, 0.5})));      // One end in
    EXPECT_FALSE(kSquare.intersects_segment(Segment({2, 0}, {3, 1})));           // Misses
    // The line crosses the square, but the segment stops short.
    EXPECT_FALSE(kSquare.intersects_segment(Segment({-2, 0.5}, {-1, 0.5})));

    // Inside the L's notch, and leaving it upward.
    EXPECT_FALSE(kL.intersects_segment(Segment({1.25, 1.5}, {1.75, 1.5})));
    EXPECT_FALSE(kL.intersects_segment(Segment({1.5, 1.5}, {1.5, 3})));

    EXPECT_FALSE(Polygon{}.intersects_segment(Segment({-1, 0}, {1, 0})));
}

TEST(Polygon, NearSegment) {
    // Parallel to the closing edge (x = 0), 0.2 outside it.
    const Segment beside({-0.2, 0.2}, {-0.2, 0.8});
    EXPECT_TRUE(kSquare.near_segment(beside, 0.25));
    EXPECT_FALSE(kSquare.near_segment(beside, 0.1));

    EXPECT_TRUE(kSquare.near_segment(Segment({0.25, 0.5}, {0.75, 0.5}), 0));  // Inside
    EXPECT_TRUE(kSquare.near_segment(Segment({-1, 0.5}, {2, 0.5}), 0));       // Crosses
}

TEST(Polygon, GetSegmentIntersections) {
    // Crosses two edges.
    std::vector<Point> points = kSquare.get_segment_intersections(Segment({-1, 0.5}, {2, 0.5}));
    ASSERT_EQ(points.size(), 2u);
    EXPECT_TRUE(contains_near(points, Point(0, 0.5)));
    EXPECT_TRUE(contains_near(points, Point(1, 0.5)));

    // Enters exactly through a vertex: both edges report it, one copy is kept.
    points = kSquare.get_segment_intersections(Segment({-1, -1}, {0.5, 0.5}));
    ASSERT_EQ(points.size(), 1u);
    EXPECT_TRUE(contains_near(points, Point(0, 0)));

    // Runs along the bottom edge: the ends of the overlap.
    points = kSquare.get_segment_intersections(Segment({-1, 0}, {2, 0}));
    ASSERT_EQ(points.size(), 2u);
    EXPECT_TRUE(contains_near(points, Point(0, 0)));
    EXPECT_TRUE(contains_near(points, Point(1, 0)));

    // Entirely inside.
    EXPECT_TRUE(kSquare.get_segment_intersections(Segment({0.25, 0.5}, {0.75, 0.5})).empty());

    // Fewer than two vertices has no edges.
    EXPECT_TRUE(Polygon({Point(0, 0)}).get_segment_intersections(Segment({-1, 0}, {1, 0})).empty());
}
