#include "rj_geometry/composite_shape.hpp"

#include <memory>
#include <vector>

#include <gtest/gtest.h>

#include "rj_geometry/circle.hpp"
#include "rj_geometry/polygon.hpp"
#include "rj_geometry/rect.hpp"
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

// Three separate subshapes: a unit circle at the origin, a unit square polygon at
// (5..6, -6..-5), and a unit rect at (-5..-4, -5..-4).
class CompositeShapeTest : public ::testing::Test {
protected:
    CompositeShapeTest() {
        cs.add(std::make_unique<Circle>(Point(0, 0), 1));
        cs.add(std::make_unique<Polygon>(
            std::vector<Point>{Point(5, -5), Point(6, -5), Point(6, -6), Point(5, -6)}));
        cs.add(std::make_unique<Rect>(Point(-5, -5), Point(-4, -4)));
    }

    CompositeShape cs;
};

}  // namespace

TEST_F(CompositeShapeTest, ContainsPoint) {
    EXPECT_TRUE(cs.contains_point({0, 0.5}));      // In circle
    EXPECT_TRUE(cs.contains_point({5.5, -5.5}));   // In polygon
    EXPECT_TRUE(cs.contains_point({-4.5, -4.5}));  // In rect

    EXPECT_FALSE(cs.contains_point(Point(0, 3)));
}

TEST_F(CompositeShapeTest, NearPoint) {
    EXPECT_TRUE(cs.near_point(Point(1, 1), 1));    // Near circle
    EXPECT_TRUE(cs.near_point(Point(5, -7), 2));   // Near polygon
    EXPECT_TRUE(cs.near_point(Point(7, -6), 2));   // Near polygon
    EXPECT_TRUE(cs.near_point(Point(-6, -6), 2));  // Near rect

    EXPECT_FALSE(cs.near_point(Point(0, 3), 1));
    EXPECT_FALSE(cs.near_point(Point(-10, -10), 1));
    EXPECT_FALSE(cs.near_point(Point(10, -1), 1));
}

TEST_F(CompositeShapeTest, IntersectsSegment) {
    EXPECT_TRUE(cs.intersects_segment(Segment({-1, 0}, {1, 0})));     // Circle
    EXPECT_TRUE(cs.intersects_segment(Segment({5, -5}, {6, -6})));    // Polygon
    EXPECT_TRUE(cs.intersects_segment(Segment({-4, -4}, {-5, -5})));  // Rect

    EXPECT_FALSE(cs.intersects_segment(Segment({-10, 1}, {-20, 0})));
}

TEST_F(CompositeShapeTest, NearSegment) {
    // Passes 0.2 above the circle; far from the other subshapes.
    const Segment over_circle({-2, 1.2}, {2, 1.2});
    EXPECT_TRUE(cs.near_segment(over_circle, 0.25));
    EXPECT_FALSE(cs.near_segment(over_circle, 0.1));

    // Passes 0.2 to the right of the polygon.
    const Segment beside_polygon({6.2, -7}, {6.2, -4});
    EXPECT_TRUE(cs.near_segment(beside_polygon, 0.25));
    EXPECT_FALSE(cs.near_segment(beside_polygon, 0.1));
}

TEST_F(CompositeShapeTest, GetSegmentIntersections) {
    // The diagonal y = x crosses the rect at two corners and the circle twice,
    // and misses the polygon. Subshapes don't overlap, so all four points count.
    const std::vector<Point> points = cs.get_segment_intersections(Segment({-6, -6}, {7, 7}));
    ASSERT_EQ(points.size(), 4u);
    EXPECT_TRUE(contains_near(points, Point(-5, -5)));
    EXPECT_TRUE(contains_near(points, Point(-4, -4)));
    EXPECT_TRUE(contains_near(points, Point(-M_SQRT1_2, -M_SQRT1_2)));
    EXPECT_TRUE(contains_near(points, Point(M_SQRT1_2, M_SQRT1_2)));
}

TEST(CompositeShape, Empty) {
    CompositeShape empty;
    const Segment seg({-1, 0}, {1, 0});

    EXPECT_FALSE(empty.contains_point({0, 0}));
    EXPECT_FALSE(empty.near_point({0, 0}, 1));
    EXPECT_FALSE(empty.intersects_segment(seg));
    EXPECT_FALSE(empty.near_segment(seg, 1));
    EXPECT_TRUE(empty.get_segment_intersections(seg).empty());
}

TEST(CompositeShape, IgnoresNullSubshape) {
    CompositeShape cs(std::unique_ptr<Shape>{});
    EXPECT_EQ(cs.size(), 0u);
    cs.add(std::unique_ptr<Shape>{});
    EXPECT_EQ(cs.size(), 0u);
}
