#pragma once

#include <cmath>
#include <optional>
#include <type_traits>

#include <math.h>

/**
 * @brief Interprets the given value as degrees and converts to radians.
 */
template <typename T>
constexpr T degrees_to_radians(T x) {
    static_assert(std::is_floating_point_v<T>, "degrees_to_radians requires a floating-point type");
    return x * static_cast<T>(M_PI) / T(180);
}

/**
 * @brief Interprets the given value as radians and converts to degrees.
 */
template <typename T>
constexpr T radians_to_degrees(T x) {
    static_assert(std::is_floating_point_v<T>, "radians_to_degrees requires a floating-point type");
    return x * T(180) / static_cast<T>(M_PI);
}

/**
 * @brief Projects the given value to an equivalent angle in [-pi, pi]
 */
template <typename T>
static inline T wrap_angle_radians(T a) {
    static_assert(std::is_floating_point_v<T>, "wrap_angle_radians requires a floating-point type");
    return std::remainder(a, static_cast<T>(2 * M_PI));
}

/**
 * @brief Determines whether two values are nearly equal
 * The default value to which tolerance is resolved is 1e-6.
 */
static bool nearly_equal(double a, double b, std::optional<double> tolerance = std::nullopt) {
    double t = tolerance.value_or(1e-6);
    return std::fabs(a - b) < t;
}
