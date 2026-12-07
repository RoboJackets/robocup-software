#pragma once

#include <cmath>

#include <math.h>

/**
 * @brief Interprets the given value as degrees and converts to radians.
 */
constexpr float degrees_to_radians(float x) {
    return (x) * static_cast<float>(M_PI) / 180.f;
}

/**
 * @brief Interprets the given value as radians and converts to degrees.
 */
constexpr float radians_to_degrees(float x) {
    return (x)*180.f / static_cast<float>(M_PI);
}

/**
 * @brief Projects the given value to an equivalent angle in [-pi, pi]
 */
template <typename T>
static inline T wrap_angle_radians(T a) {
    return remainder(a, 2 * M_PI);
}

static bool nearly_equal(double a, double b, double tolerance = 1e-4) {
    return std::fabs(a - b) < tolerance;
}
