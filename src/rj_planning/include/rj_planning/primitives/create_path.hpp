#pragma once

#include <optional>
#include <random>

#include <rj_motion_primitives/planning/trajectory.hpp>
#include <rj_planning/obstacle_set.hpp>
#include <rj_planning/primitives/motion_constraints.hpp>
#include <rj_vision_filter/field_dimensions.hpp>

#include "rj_planning/primitives/intermediate_params.hpp"
#include "rj_planning/primitives/path_smoothing.hpp"
#include "rj_planning/primitives/velocity_profiling.hpp"
#include "rj_planning/trajectory_utils.hpp"

namespace planning::CreatePath {

/**
 * Generate a smooth path from start to goal disregarding obstacles.
 */
Trajectory simple(
    const LinearMotionInstant& start, const LinearMotionInstant& goal,
    const MotionConstraints& motion_constraints, RJ::Time start_time,
    const std::vector<rj_geometry::Point>& intermediate_points = {});

Trajectory intermediate(const LinearMotionInstant& start, const LinearMotionInstant& goal,
                        const MotionConstraints& motion_constraints, RJ::Time start_time,
                        const ObstacleSet& obstacles, const FieldDimensions& field_dimensions,
                        unsigned int robot_id, const IntermediateParams& intermediate_params);

std::vector<rj_geometry::Point> get_intermediates(const LinearMotionInstant& start,
                                                  const LinearMotionInstant& goal,
                                                  unsigned int robot_id,
                                                  const IntermediateParams& intermediate_params);
}  // namespace planning::CreatePath
