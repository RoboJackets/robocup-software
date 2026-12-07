#include "rj_geometry/util.hpp"

#include <cmath>
#include <type_traits>

#include <gtest/gtest.h>

namespace rj_geometry::Testing {

TEST(Util, wrap_angle_radians) {
    constexpr double kTol = 1e-9;

    // Already in range: unchanged
    EXPECT_NEAR(wrap_angle_radians(0.0), 0.0, kTol);
    EXPECT_NEAR(wrap_angle_radians(1.0), 1.0, kTol);
    EXPECT_NEAR(wrap_angle_radians(-1.0), -1.0, kTol);

    // Output is signed [-pi, pi], not [0, 2pi)
    EXPECT_NEAR(wrap_angle_radians(3 * M_PI / 2), -M_PI / 2, kTol);
    EXPECT_NEAR(wrap_angle_radians(-3 * M_PI / 2), M_PI / 2, kTol);
    EXPECT_NEAR(wrap_angle_radians(7.0), 7.0 - 2 * M_PI, kTol);

    // Odd multiples of pi land on the boundary
    EXPECT_NEAR(std::abs(wrap_angle_radians(5 * M_PI)), M_PI, kTol);
    EXPECT_NEAR(std::abs(wrap_angle_radians(-5 * M_PI)), M_PI, kTol);

    // Float input returns a float in the same range
    auto f = wrap_angle_radians(static_cast<float>(3 * M_PI / 2));
    static_assert(std::is_same_v<decltype(f), float>);
    EXPECT_NEAR(f, -M_PI / 2, 1e-5);
}

TEST(Util, degrees_radians_conversion) {
    // double in, double out, at full double precision
    auto r = degrees_to_radians(90.0);
    static_assert(std::is_same_v<decltype(r), double>);
    EXPECT_NEAR(r, M_PI / 2, 1e-12);
    EXPECT_NEAR(radians_to_degrees(M_PI), 180.0, 1e-12);

    // float in, float out
    auto rf = degrees_to_radians(90.0f);
    static_assert(std::is_same_v<decltype(rf), float>);
    EXPECT_NEAR(rf, M_PI / 2, 1e-6);
    auto df = radians_to_degrees(static_cast<float>(M_PI));
    static_assert(std::is_same_v<decltype(df), float>);
    EXPECT_NEAR(df, 180.0, 1e-4);

    // Round trip and negative angles
    EXPECT_NEAR(radians_to_degrees(degrees_to_radians(-37.5)), -37.5, 1e-12);

    // Usable at compile time
    static_assert(degrees_to_radians(180.0) > 3.14159 && degrees_to_radians(180.0) < 3.1416);
}

}  // namespace rj_geometry::Testing
