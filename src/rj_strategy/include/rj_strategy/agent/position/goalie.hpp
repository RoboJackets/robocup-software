#pragma once

#include <cmath>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <spdlog/spdlog.h>

#include <rj_geometry/geometry_conversions.hpp>
#include <rj_geometry/point.hpp>
#include <rj_planning_msgs/action/robot_move.hpp>
#include <rj_time/time.hpp>
#include <rj_time/time_adapters.hpp>
#include <rj_vision_filter/world_state.hpp>

#include "rj_strategy/agent/position.hpp"
#include "rj_strategy/agent/position_utils.hpp"

namespace strategy {

/*
 * The Goalie position handles goalie behavior: blocking shots, passing to teammates, and clearing
 * the ball.
 */
class Goalie : public Position {
public:
    Goalie(int r_id);
    ~Goalie() override = default;
    Goalie(Position&& other);

    void derived_acknowledge_pass() override;
    void derived_pass_ball() override;
    void derived_acknowledge_ball_in_transit() override;

    std::string get_current_state() override;

    std::string get_state_name() const override {
        return std::string(state_to_name(latest_state_));
    }

private:
    // point goalie will aim for when clearing balls
    const rj_geometry::Point clear_point_{0.0, 4.5};

    // temp
    int send_idle_ct_ = 0;

    // see Position superclass
    std::optional<RobotIntent> derived_get_task(RobotIntent intent) override;

    // possible states of the Goalie
    enum State {
        IDLING,          // doing nothing
        BLOCKING,        // blocking the ball from reaching the goal
        CLEARING,        // clearing the ball out of the goal box
        PREPARING_SHOT,  // pivot around ball in preparation for shot
        BALL_NOT_FOUND,  // the ball is not in play
        RECEIVING,       // physically intercepting the ball from a pass
        PASSING,         // physically kicking the ball at another robot
        FACING,          // turning to face the passing robot
        PENALTY,         // stay on baseline for penalty kick
    };

    /*
     * @return true if ball is heading towards goal at some minimum speed threshold
     */
    bool shot_on_goal_detected(WorldState* world_state);

    /*
     * Provide an updated state for the Goalie state machine based
     * on the current world state.
     *
     * e.g. when shot on goal detected, Goalie should intercept the
     * ball
     *
     * @return current State to set Goalie's state machine to
     */
    State update_state();

    /*
     * Based on the Goalie's current state, send a motion_command
     * to the planner node.
     *
     * @param intent RobotIntent to add the desired motion_command
     * to
     *
     * @return matching return type of derived_get_task() (see
     * above)
     */
    std::optional<RobotIntent> state_to_task(RobotIntent intent);

    // current state of Goalie (state machine)
    State latest_state_ = IDLING;

    static constexpr std::string_view state_to_name(State s) {
        switch (s) {
            case IDLING:
                return "IDLING";
            case BLOCKING:
                return "BLOCKING";
            case CLEARING:
                return "CLEARING";
            case PREPARING_SHOT:
                return "PREPARING_SHOT";
            case BALL_NOT_FOUND:
                return "BALL_NOT_FOUND";
            case RECEIVING:
                return "RECEIVING";
            case PASSING:
                return "PASSING";
            case FACING:
                return "FACING";
            case PENALTY:
                return "PENALTY";
        }
    }

    rj_geometry::Point penalty_location();
};

}  // namespace strategy
