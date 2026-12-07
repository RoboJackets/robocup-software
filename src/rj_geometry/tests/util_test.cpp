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

}  // namespace rj_geometry::Testing
