/**
 * @file robot_hardware_params.hpp
 * @author Nathaniel Wert (nwert3@gatech.edu)
 * @brief Hardware limits for the robot, used for converting from ros parameters
 * to the robot's control messages.
 * @version 0.1
 * @date 2026-11-24
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

namespace radio {

/**
 * @brief Kicker and dribbler limits needed to convert setpoints into robot
 * or simulator commands. The radio node reads these from its params.
 */
struct RobotHardwareParams {
    // Chip speed range (m/s) that maps onto the chipper's 0..kMaxKick strength.
    double min_chip_speed;
    double max_chip_speed;
    // Chip angle sent to the simulator (degrees).
    double chip_angle;
    // Simulator dribbler speed at full dribble (rpm).
    double max_dribbler_speed;
};

}  // namespace radio