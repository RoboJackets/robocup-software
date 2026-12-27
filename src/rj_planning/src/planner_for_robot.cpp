#include "rj_planning/planner_for_robot.hpp"

namespace planning {

PlannerForRobot::PlannerForRobot(int robot_id, rclcpp::Node::SharedPtr node,
                                 std::shared_ptr<TrajectoryCollection> robot_trajectories,
                                 const GlobalState& global_state,
                                 std::shared_ptr<const PlanningParams> params)
    : node_{node},
      params_{std::move(params)},
      robot_id_{robot_id},
      robot_trajectories_{robot_trajectories},
      global_state_{global_state},
      debug_draw_{node->shared_from_this(), fmt::format("planning_{}", robot_id)} {
    // create map of {planner name -> planner}
    path_planners_[GoalieIdlePathPlanner().name()] = std::make_unique<GoalieIdlePathPlanner>();
    path_planners_[InterceptPathPlanner().name()] = std::make_unique<InterceptPathPlanner>();
    path_planners_[PathTargetPathPlanner().name()] = std::make_unique<PathTargetPathPlanner>();
    path_planners_[SettlePathPlanner().name()] = std::make_unique<SettlePathPlanner>();
    path_planners_[CollectPathPlanner().name()] = std::make_unique<CollectPathPlanner>();
    path_planners_[LineKickPathPlanner().name()] = std::make_unique<LineKickPathPlanner>();
    path_planners_[PivotPathPlanner().name()] = std::make_unique<PivotPathPlanner>();
    path_planners_[LinePivotPathPlanner().name()] = std::make_unique<LinePivotPathPlanner>();
    path_planners_[RotatePathPlanner().name()] = std::make_unique<RotatePathPlanner>();
    path_planners_[EscapeObstaclesPathPlanner().name()] =
        std::make_unique<EscapeObstaclesPathPlanner>();

    // publish paths to control
    trajectory_topic_ = node_->create_publisher<Trajectory::Msg>(
        planning::topics::trajectory_topic(robot_id), rclcpp::QoS(1).transient_local());

    // publish kicker/dribbler cmds directly to radio
    manipulator_pub_ = node->create_publisher<rj_control_msgs::msg::ManipulatorSetpoint>(
        control::topics::manipulator_setpoint_topic(robot_id), rclcpp::QoS(10));

    // for ball sense and possession
    robot_status_sub_ = node_->create_subscription<rj_radio_msgs::msg::RobotStatus>(
        radio::topics::robot_status_topic(robot_id), rclcpp::QoS(1),
        [this](rj_radio_msgs::msg::RobotStatus::SharedPtr status) {  // NOLINT
            had_break_beam_ = status->has_ball_sense;
        });

    // For hypothetical path planning
    hypothetical_path_service_ = node_->create_service<rj_planning_msgs::srv::PlanHypotheticalPath>(
        fmt::format("hypothetical_trajectory_robot_{}", robot_id),
        [this](const std::shared_ptr<rj_planning_msgs::srv::PlanHypotheticalPath::Request> request,
               std::shared_ptr<rj_planning_msgs::srv::PlanHypotheticalPath::Response> response) {
            plan_hypothetical_robot_path(request, response);
        });
}

void PlannerForRobot::execute_intent(const RobotIntent& intent) {
    if (robot_alive()) {
        // plan a path and send it to control
        auto plan_request = make_request(intent);

        auto trajectory = safe_plan_for_robot(plan_request);
        Trajectory::Msg trajectory_msg;
        rclcpp::TypeAdapter<Trajectory, Trajectory::Msg>::convert_to_ros_message(trajectory,
                                                                                 trajectory_msg);
        trajectory_topic_->publish(trajectory_msg);

        if (intent.dribbler_mode != RobotIntent::DribblerMode::DEFAULT) {
            trajectory.dribbler_speed =
                (intent.dribbler_mode == RobotIntent::DribblerMode::ON) ? 255.0 : 0.0;
        }

        switch (intent.trigger_mode) {
            case RobotIntent::TriggerMode::STAND_DOWN:
                trajectory.trigger_mode = planning::Trajectory::TriggerMode::STAND_DOWN;
                break;
            case RobotIntent::TriggerMode::IMMEDIATE:
                trajectory.trigger_mode = planning::Trajectory::TriggerMode::IMMEDIATE;
                break;
            case RobotIntent::TriggerMode::ON_BREAK_BEAM:
                trajectory.trigger_mode = planning::Trajectory::TriggerMode::ON_BREAK_BEAM;
                break;
            default:
                break;
        }

        switch (intent.shoot_mode) {
            case RobotIntent::ShootMode::CHIP:
                trajectory.shoot_mode = planning::Trajectory::ShootMode::CHIP;
                break;
            case RobotIntent::ShootMode::KICK:
                trajectory.shoot_mode = planning::Trajectory::ShootMode::KICK;
                break;
        }

        // send the kick/dribble commands to the radio
        manipulator_pub_->publish(
            rj_control_msgs::build<rj_control_msgs::msg::ManipulatorSetpoint>()
                .shoot_mode(trajectory.shoot_mode)
                .trigger_mode(trajectory.trigger_mode)
                .kick_speed(intent.kick_speed)
                .dribbler_speed(trajectory.dribbler_speed));
    }
}

void PlannerForRobot::plan_hypothetical_robot_path(
    const std::shared_ptr<rj_planning_msgs::srv::PlanHypotheticalPath::Request>& request,
    std::shared_ptr<rj_planning_msgs::srv::PlanHypotheticalPath::Response>& response) {
    /* const auto intent = rj_convert::convert_from_ros(request->intent); */
    /* auto plan_request = make_request(intent); */
    /* auto trajectory = safe_plan_for_robot(plan_request); */
    /* RJ::Seconds trajectory_duration = trajectory.duration(); */
    /* Response estimate conversion used to happen here. */
}

std::optional<RJ::Seconds> PlannerForRobot::get_time_left() const {
    return std::nullopt;
}

PlanRequest PlannerForRobot::make_request(const RobotIntent& intent) {
    // pass global_state_ directly
    const auto* world_state = global_state_.world_state();
    const auto goalie_id = global_state_.goalie_id();
    const auto play_state = global_state_.play_state();

    float min_dist_from_ball{};
    float max_robot_speed{};
    float max_dribbler_speed{};
    float max_kick_speed{};

    // Global Overrides
    switch (play_state.state()) {
        case PlayState::State::Halt:
            min_dist_from_ball = 0;
            max_robot_speed = 0;
            max_dribbler_speed = 0;
            max_kick_speed = 0;
            break;
        case PlayState::State::Stop:
            min_dist_from_ball = 0.5;
            max_robot_speed = 1.4;
            max_dribbler_speed = 0;
            max_kick_speed = 0;
            break;
        case PlayState::State::Setup:
            // TODO(jacksherling): this is a hacky solution for us to stop kicking the ball by
            // accident in kickoff, not an actual league rule
            min_dist_from_ball = 0.2;
            max_robot_speed = 1.4;
            max_dribbler_speed = 255;
            max_kick_speed = 15;
            break;
        case PlayState::State::Ready:
            if (play_state.is_their_restart() &&
                (play_state.is_free_kick() || play_state.is_kickoff())) {
                min_dist_from_ball = 0.5;
                max_robot_speed = 1.4;
                max_dribbler_speed = 0;
                max_kick_speed = 0;
                break;
            }
        case PlayState::State::Playing:
        default:

            min_dist_from_ball = 0;
            // Unbounded speed. Setting to -1 or 0 crashes planner, so use large
            // number instead.
            max_robot_speed = 1.4;
            max_dribbler_speed = 255;
            max_kick_speed = 15;
            break;
    }

    // publish new necessary information

    const auto& robot = world_state->our_robots.at(robot_id_);
    const auto start = RobotInstant{robot.pose, robot.velocity, robot.timestamp};

    const auto def_area_obstacles = global_state_.def_area_obstacles();
    std::vector<std::shared_ptr<rj_geometry::Shape>> field_obstacles = intent.local_obstacles;
    const bool is_goalie = goalie_id == robot_id_;
    if (!is_goalie) {
        field_obstacles.insert(field_obstacles.end(), def_area_obstacles.begin(),
                               def_area_obstacles.end());
    }

    const std::shared_ptr<const PlanningParams>& params = params_;
    RobotConstraints constraints{MotionConstraints{params->constraints.max_translational_speed,
                                                   params->constraints.max_translational_accel},
                                 RotationConstraints{params->constraints.max_rotational_speed,
                                                     params->constraints.max_rotational_accel}};
    // NOTE: the play-state cap below replaces constraints.max_translational_speed
    // rather than limiting it, as it always has. So max_translational_speed has
    // no effect today; real_params.yaml sets it to 1.0 while robots run at 1.4.
    MotionCommand motion_command;
    // Attempting to create trajectories with max speeds <= 0 crashes the planner
    if (max_robot_speed == 0.0f) {
        // If override speed is set to 0,
        // force HALT by replacing the MotionCommand with an empty one.
        motion_command = MotionCommand{};
    } else if (max_robot_speed < 0.0f) {
        // If override speed set to negative, assume infinity.
        // Negative numbers cause crashes, but 10 m/s is an effectively infinite limit.
        motion_command = intent.motion_command;
        constraints.mot.max_speed = 2.0f;
    } else {
        motion_command = intent.motion_command;
        constraints.mot.max_speed = max_robot_speed;
    }

    float kick_speed = min(intent.kick_speed, max_kick_speed);

    return PlanRequest{start,
                       motion_command,
                       constraints,
                       std::move(field_obstacles),
                       robot_trajectories_,
                       static_cast<unsigned int>(robot_id_),
                       world_state,
                       play_state,
                       global_state_.field_dimensions(),
                       params,
                       intent.priority,
                       &debug_draw_,
                       had_break_beam_,
                       min_dist_from_ball,
                       kick_speed,
                       intent.trigger_mode,
                       intent.dribbler_mode};
}

Trajectory PlannerForRobot::unsafe_plan_for_robot(const planning::PlanRequest& request) {
    if (path_planners_.count(request.motion_command.name) == 0) {
        throw std::runtime_error(fmt::format("ID {}: MotionCommand name <{}> does not exist!",
                                             robot_id_, request.motion_command.name));
    }

    // get Trajectory from the planner requested in MotionCommand
    current_path_planner_ = path_planners_[request.motion_command.name].get();
    Trajectory trajectory = current_path_planner_->plan(request);

    if (trajectory.empty()) {
        // empty Trajectory means current_path_planner_ has failed
        // if current_path_planner_ fails, reset it before throwing exception
        current_path_planner_->reset();
        throw std::runtime_error(fmt::format("PathPlanner <{}> failed to create valid Trajectory!",
                                             current_path_planner_->name()));
    }

    if (!trajectory.angles_valid()) {
        throw std::runtime_error(fmt::format("Trajectory returned from <{}> has no angle profile!",
                                             current_path_planner_->name()));
    }

    if (!trajectory.time_created().has_value()) {
        throw std::runtime_error(fmt::format("Trajectory returned from <{}> has no timestamp!",
                                             current_path_planner_->name()));
    }

    return trajectory;
}

Trajectory PlannerForRobot::safe_plan_for_robot(const planning::PlanRequest& request) {
    Trajectory trajectory;
    try {
        trajectory = unsafe_plan_for_robot(request);
    } catch (std::runtime_error exception) {
        SPDLOG_WARN("PelannerForRobot {} error caught: {}", robot_id_, exception.what());
        // SPDLOG_WARN("PlannerForRobot {}: Defaulting to EscapeObstaclesPathPlanner", robot_id_);

        current_path_planner_ = default_path_planner_.get();
        trajectory = current_path_planner_->plan(request);
        // TODO(Kevin): planning should be able to send empty Trajectory
        // without crashing, instead of resorting to default planner
        // (currently the ros_convert throws "cannot serialize trajectory with
        // invalid angles")
    }

    // draw robot's desired path
    std::vector<rj_geometry::Point> path;
    std::transform(trajectory.instants().begin(), trajectory.instants().end(),
                   std::back_inserter(path),
                   [](const auto& instant) { return instant.position(); });
    debug_draw_.draw_path(path);

    // draw robot's desired endpoint
    debug_draw_.draw_circle(rj_geometry::Circle(path.back(), kRobotRadius), Qt::black);

    // draw obstacles for this robot
    // TODO: these will stack atop each other, since each robot draws obstacles
    debug_draw_.draw_shapes(request.field_obstacles, QColor(255, 0, 0, 30));

    debug_draw_.publish();

    return trajectory;
}

bool PlannerForRobot::robot_alive() const {
    return global_state_.world_state()->our_robots.at(robot_id_).visible &&
           RJ::now() <
               global_state_.world_state()->last_updated_time + RJ::Seconds(params_->timeout);
}

bool PlannerForRobot::is_done() const {
    // no segfaults
    if (current_path_planner_ == nullptr) {
        return false;
    }

    if (current_path_planner_->is_done()) {
        current_path_planner_->reset();
        return true;
    }
    return false;
}

}  // namespace planning
