#include "rj_geometry/segment.hpp"

#include <vector>

#include <gtest/gtest.h>

#include "rj_geometry/circle.hpp"
#include "rj_geometry/util.hpp"

using namespace rj_geometry;

TEST(Segment, dist_to) {
    Segment test(Point(5, -1), Point(10, 4));

    ASSERT_FLOAT_EQ(0, test.dist_to(Point(5, -1)));
    ASSERT_FLOAT_EQ(Point(10, 4).dist_to(Point(13, 7)), test.dist_to(Point(13, 7)));
    ASSERT_FLOAT_EQ(sqrt(2), test.dist_to(Point(7, 3)));
    Point test_point(Point(5, -1) + Point(15, 0));
    ASSERT_FLOAT_EQ(Point(10, 4).dist_to(test_point), test.dist_to(test_point));
}

TEST(Segment, intersects) {
    Segment test(Point(5, -1), Point(10, 4));
    Point temp(9, 2);
    ASSERT_FALSE(test.intersects(Segment(Point(0, 0), Point(1, 1)), &temp));
    ASSERT_EQ(Point(9, 2), temp);

    ASSERT_FALSE(test.intersects(Segment(Point(-14.5, 5), Point(-10, 4)), &temp));
    ASSERT_FALSE(test.intersects(Segment(Point(-14.5, 5), Point(6.3635, 0.36367)), &temp));
    ASSERT_TRUE(test.intersects(Segment(Point(-14.5, 5), Point(6.37, 0.362226)), &temp));
    ASSERT_TRUE(Point::nearly_equals(Point(6.36364, 0.36364), temp, 1e-4));

    ASSERT_TRUE(test.intersects(Segment(Point(6.3635, 0.36367), Point(6.37, 0.362226)), &temp));
    ASSERT_TRUE(Point::nearly_equals(Point(6.36364, 0.36364), temp, 1e-4));

    ASSERT_FALSE(test.intersects(Segment(Point(6.37, 0.362226), Point(1000, -220.444)), &temp));

    ASSERT_TRUE(Segment(Point(6.3635, 0.36367), Point(6.37, 0.362226)).intersects(test, &temp));
    ASSERT_TRUE(Point::nearly_equals(Point(6.36364, 0.36364), temp, 1e-4));

    ASSERT_FALSE(Segment(Point(6.37, 0.362226), Point(1000, -220.444)).intersects(test, &temp));
}

TEST(Segment, nearest_point) {
    Segment test(Point(2.5, -0.5), Point(-4.5, 6.5));

    ASSERT_TRUE(Point::nearly_equals(Point(1, 1), test.nearest_point(Point(1, 1))))
        << test.nearest_point(Point(1, 1));
    ASSERT_TRUE(Point::nearly_equals(Point(1, 1), test.nearest_point(Point(0, 0))));
    test = Segment(Point(-2.5, 4.5), Point(-4.5, 6.5));

    ASSERT_TRUE(Point::nearly_equals(Point(-2.5, 4.5), test.nearest_point(Point(1, 1))));
    ASSERT_TRUE(Point::nearly_equals(Point(-2.5, 4.5), test.nearest_point(Point(0, 0))));

    test = Segment(Point(5, -1), Point(10, 4));

    ASSERT_TRUE(Point::nearly_equals(Point(5, -1), test.nearest_point(Point(5, -1))));
    ASSERT_TRUE(Point::nearly_equals(Point(10, 4), test.nearest_point(Point(13, 7))))
        << test.nearest_point(Point(13, 7));
}

TEST(Segment, intersects_collinear) {
    // intersects() reports crossings only. Collinear overlap is
    // intersection_points' job.
    EXPECT_FALSE(Segment(Point(0, 0), Point(2, 0)).intersects(Segment(Point(1, 0), Point(3, 0))));
}

TEST(Segment, intersects_circle) {
    EXPECT_TRUE(Segment(Point(-2, 0.5), Point(2, 0.5)).intersects(Circle(Point(0, 0), 1)));
    EXPECT_FALSE(Segment(Point(-2, 1.5), Point(2, 1.5)).intersects(Circle(Point(0, 0), 1)));
}

TEST(Segment, intersection_points) {
    const Segment a(Point(0, 0), Point(2, 0));

    // A proper crossing.
    std::vector<Point> points =
        Segment(Point(0, 0), Point(2, 2)).intersection_points(Segment(Point(0, 2), Point(2, 0)));
    ASSERT_EQ(points.size(), 1u);
    EXPECT_TRUE(Point::nearly_equals(points[0], Point(1, 1)));

    // Touching at an endpoint.
    points = a.intersection_points(Segment(Point(2, 0), Point(2, 1)));
    ASSERT_EQ(points.size(), 1u);
    EXPECT_TRUE(Point::nearly_equals(points[0], Point(2, 0)));

    // Parallel but not collinear.
    EXPECT_TRUE(a.intersection_points(Segment(Point(0, 1), Point(2, 1))).empty());

    // Collinear and overlapping: the ends of the overlap.
    points = a.intersection_points(Segment(Point(1, 0), Point(3, 0)));
    ASSERT_EQ(points.size(), 2u);
    EXPECT_TRUE(Point::nearly_equals(points[0], Point(1, 0)));
    EXPECT_TRUE(Point::nearly_equals(points[1], Point(2, 0)));

    // Collinear and disjoint.
    EXPECT_TRUE(a.intersection_points(Segment(Point(3, 0), Point(4, 0))).empty());

    // A degenerate segment on the other segment, and off it.
    points = Segment(Point(1, 0), Point(1, 0)).intersection_points(a);
    ASSERT_EQ(points.size(), 1u);
    EXPECT_TRUE(Point::nearly_equals(points[0], Point(1, 0)));
    EXPECT_TRUE(Segment(Point(1, 1), Point(1, 1)).intersection_points(a).empty());
}

TEST(Segment, near_segment) {
    const Segment a(Point(0, 0), Point(2, 0));

    // Crossing.
    EXPECT_TRUE(a.near_segment(Segment(Point(1, -1), Point(1, 1)), 0));

    // Parallel, 0.5 away.
    const Segment parallel(Point(0, 0.5), Point(2, 0.5));
    EXPECT_TRUE(a.near_segment(parallel, 0.6));
    EXPECT_FALSE(a.near_segment(parallel, 0.4));

    // Collinear with a gap of 1 between the ends.
    const Segment after(Point(3, 0), Point(4, 0));
    EXPECT_TRUE(a.near_segment(after, 1));
    EXPECT_FALSE(a.near_segment(after, 0.9));
}
