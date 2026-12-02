#pragma once

#include <rj_geometry/transform_matrix.hpp>
#include <rj_vision_filter/field_dimensions.hpp>

namespace referee {

/**
 * Returns the angle to rotate the vision frame by to line it up with our team frame.
 * @param defend_plus_x Whether our (defended) goal has positive x-coordinate in the vision frame
 * @return -pi/2 if we defend +x, otherwise pi/2
 */
[[nodiscard]] double team_angle(bool defend_plus_x);

/**
 * Build the world_to_team matrix. Multiplying a point in vision coordinates (origin at the center
 * of the field) by this matrix yields a point in team coordinates (origin at our goal).
 * @param defend_plus_x Whether our (defended) goal has positive x-coordinate in the vision frame
 */
[[nodiscard]] rj_geometry::TransformMatrix world_to_team(const FieldDimensions& dimensions,
                                                         bool defend_plus_x);

}  // namespace referee
