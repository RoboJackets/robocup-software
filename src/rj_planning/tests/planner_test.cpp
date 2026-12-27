#include <algorithm>
#include <fstream>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <rj_geometry/pose.hpp>
#include <rj_motion_primitives/planning/instant.hpp>
#include <rj_motion_primitives/planning/motion_command.hpp>
#include <rj_motion_primitives/planning/trajectory.hpp>
#include <rj_referee/play_state.hpp>
#include <rj_vision_filter/field_dimensions.hpp>

#include "rj_planning/plan_request.hpp"
#include "rj_planning/planners/collect_path_planner.hpp"
#include "rj_planning/planners/path_target_path_planner.hpp"
#include "rj_planning/planners/settle_path_planner.hpp"
#include "rj_planning/utils/testing_utils.hpp"

/*
 * If these tests are failing, run again with the flag --gtest_break_on_failure
 * it makes debugging a lot easier
 */

using namespace planning;
using namespace rj_geometry;
using namespace planning::TestingUtils;

namespace {
// Loads the /planner section of sim_params.yaml the same way PlannerNode does,
// so these tests also fail if the YAML is missing a planning param.
struct PlannerTestParams {
    std::shared_ptr<rclcpp::Node> node;
    std::shared_ptr<const PlanningParams> params;

    PlannerTestParams() {
        rclcpp::init(0, nullptr);
        node = std::make_shared<rclcpp::Node>(
            "planner",
            rclcpp::NodeOptions{}.arguments({"--ros-args", "--params-file", RJ_SIM_PARAMS_FILE}));
        params = std::make_shared<const PlanningParams>(load_planning_params(*node));
    }

    ~PlannerTestParams() {
        node.reset();
        rclcpp::shutdown();
    }
};

std::shared_ptr<const PlanningParams> planning_params() {
    static PlannerTestParams test_params;
    return test_params.params;
}
}  // namespace

TEST(Planning, path_target_random) {
    std::mt19937 gen(1337);

    WorldState world_state;
    PathTargetPathPlanner planner;
    FieldDimensions field_dimensions;

    int failure_count = 0;
    for (int i = 0; i < 1000; i++) {
        std::vector<std::shared_ptr<Shape>> obstacles;
        int num_obstacles = TestingUtils::random(&gen, 2, 5);
        for (int j = 0; j < num_obstacles; j++) {
            obstacles.push_back(std::make_shared<Circle>(
                Point{TestingUtils::random(&gen, -2.0, 2.0), TestingUtils::random(&gen, .5, 1.5)},
                .2));
        }
        auto start = random_instant(&gen);

        // If we start in an obstacle planning will trivially fail. We don't
        // care about this case.
        if (std::any_of(obstacles.begin(), obstacles.end(),
                        [&](const auto& obstacle) { return obstacle->hit_by_robot(start.position()); })) {
            continue;
        }

        LinearMotionInstant goal = random_instant(&gen).linear_motion();
        PlayState play_state = PlayState::halt();
        PlanRequest request{start,
                            MotionCommand{"path_target", goal},
                            RobotConstraints{},
                            obstacles,
                            {},
                            0,
                            &world_state,
                            play_state,
                            field_dimensions,
                            planning_params(),
                            2,
                            nullptr};
        Trajectory path = planner.plan(std::move(request));

        if (path.empty()) {
            failure_count++;
            continue;
        }

        if (!check_trajectory_continuous(path, RobotConstraints{})) {
            std::cout << "Saving to /tmp/out.csv" << std::endl;
            std::ofstream file("/tmp/out.csv");
            for (auto cursor = path.cursor_begin(); cursor.has_value(); cursor.advance(0.05s)) {
                auto instant = cursor.value();
                file << RJ::Seconds(instant.stamp - RJ::now()) << ", " << instant.position().x()
                     << ", " << instant.position().y() << ", " << instant.linear_velocity().x()
                     << ", " << instant.linear_velocity().y() << std::endl;
            }
            EXPECT_FALSE(true);
        }

        // EXPECT_TRUE(check_trajectory_continuous(path, RobotConstraints{}));
    }

    EXPECT_LT(failure_count, 150) << "Failure rate should be less than 15 percent for path target";
}

TEST(Planning, collect_basic) {
    WorldState world_state;
    FieldDimensions field_dimensions;
    world_state.ball.position = Point{1, 1};
    world_state.ball.velocity = Point{0, 0};
    world_state.ball.timestamp = RJ::now();
    PlayState play_state = PlayState::playing();  // Some planners now return no trajectory in halt
    PlanRequest request{RobotInstant{{}, {}, RJ::now()},
                        MotionCommand{"collect"},
                        RobotConstraints{},
                        std::vector<std::shared_ptr<Shape>>{},
                        {},
                        0,
                        &world_state,
                        play_state,
                        field_dimensions,
                        planning_params(),
                        2,
                        nullptr};
    CollectPathPlanner planner;
    Trajectory path = planner.plan(std::move(request));
    EXPECT_TRUE(check_trajectory_continuous(path, RobotConstraints{}));
}

TEST(Planning, collect_obstructed) {
    WorldState world_state;
    FieldDimensions field_dimensions;
    world_state.ball.position = Point{1, 1};
    world_state.ball.velocity = Point{0, 0};
    world_state.ball.timestamp = RJ::now();
    std::vector<std::shared_ptr<Shape>> obstacles;
    obstacles.push_back(std::make_shared<Circle>(Point{.5, .5}, .2));
    PlayState play_state = PlayState::playing();  // Some planners now return no trajectory in halt
    PlanRequest request{RobotInstant{{}, {}, RJ::now()},
                        MotionCommand{"collect"},
                        RobotConstraints{},
                        obstacles,
                        {},
                        0,
                        &world_state,
                        play_state,
                        field_dimensions,
                        planning_params(),
                        2,
                        nullptr};
    CollectPathPlanner planner;
    Trajectory path = planner.plan(std::move(request));
    EXPECT_TRUE(check_trajectory_continuous(path, RobotConstraints{}));
}

TEST(Planning, collect_pointless_obs) {
    WorldState world_state;
    FieldDimensions field_dimensions;
    world_state.ball.position = Point{1, 1};
    world_state.ball.velocity = Point{0, 0};
    world_state.ball.timestamp = RJ::now();
    std::vector<std::shared_ptr<Shape>> obstacles;
    obstacles.push_back(std::make_shared<Circle>(Point{2, 2}, .2));
    obstacles.push_back(std::make_shared<Circle>(Point{3, 3}, .2));
    obstacles.push_back(std::make_shared<Circle>(Point{-2, 3}, .2));
    obstacles.push_back(std::make_shared<Circle>(Point{0, 5}, .2));
    PlayState play_state = PlayState::playing();  // Some planners now return no trajectory in halt
    PlanRequest request{RobotInstant{{}, {}, RJ::now()},
                        MotionCommand{"collect"},
                        RobotConstraints{},
                        obstacles,
                        {},
                        0,
                        &world_state,
                        play_state,
                        field_dimensions,
                        planning_params(),
                        2,
                        nullptr};
    CollectPathPlanner planner;
    Trajectory path = planner.plan(std::move(request));
    EXPECT_TRUE(check_trajectory_continuous(path, RobotConstraints{}));
}

TEST(Planning, collect_moving_ball_quick) {
    WorldState world_state;
    FieldDimensions field_dimensions;
    world_state.ball.position = Point{-1, 1};
    world_state.ball.velocity = Point{-0.03, 0.3};
    world_state.ball.timestamp = RJ::now();
    std::vector<std::shared_ptr<Shape>> obstacles;
    obstacles.push_back(std::make_shared<Circle>(Point{0, .5}, .2));
    PlayState play_state = PlayState::playing();  // Some planners now return no trajectory in halt
    PlanRequest request{RobotInstant{{}, {}, RJ::now()},
                        MotionCommand{"collect"},
                        RobotConstraints{},
                        obstacles,
                        {},
                        0,
                        &world_state,
                        play_state,
                        field_dimensions,
                        planning_params(),
                        2,
                        nullptr};
    CollectPathPlanner planner;
    Trajectory path = planner.plan(std::move(request));
    EXPECT_TRUE(check_trajectory_continuous(path, RobotConstraints{}));
}

TEST(Planning, collect_moving_ball_slow) {
    WorldState world_state;
    FieldDimensions field_dimensions;
    world_state.ball.position = Point{-1, 1};
    world_state.ball.velocity = Point{0, 0.1};
    world_state.ball.timestamp = RJ::now();
    std::vector<std::shared_ptr<Shape>> obstacles;
    obstacles.push_back(std::make_shared<Circle>(Point{-0.5, .5}, .2));
    PlayState play_state = PlayState::playing();  // Some planners now return no trajectory in halt
    PlanRequest request{RobotInstant{{}, {}, RJ::now()},
                        MotionCommand{"collect"},
                        RobotConstraints{},
                        obstacles,
                        {},
                        0,
                        &world_state,
                        play_state,
                        field_dimensions,
                        planning_params(),
                        2,
                        nullptr};
    CollectPathPlanner planner;
    Trajectory path = planner.plan(std::move(request));
    EXPECT_TRUE(check_trajectory_continuous(path, RobotConstraints{}));
}

TEST(Planning, collect_moving_ball_slow_2) {
    WorldState world_state;
    FieldDimensions field_dimensions;
    world_state.ball.position = Point{-1, 1};
    world_state.ball.velocity = Point{0.01, 0.05};
    world_state.ball.timestamp = RJ::now();
    std::vector<std::shared_ptr<Shape>> obstacles;
    obstacles.push_back(std::make_shared<Circle>(Point{0, .5}, .2));
    PlayState play_state = PlayState::playing();  // Some planners now return no trajectory in halt
    PlanRequest request{RobotInstant{{}, {}, RJ::now()},
                        MotionCommand{"collect"},
                        RobotConstraints{},
                        obstacles,
                        {},
                        0,
                        &world_state,
                        play_state,
                        field_dimensions,
                        planning_params(),
                        2,
                        nullptr};
    CollectPathPlanner planner;
    Trajectory path = planner.plan(std::move(request));
    EXPECT_TRUE(check_trajectory_continuous(path, RobotConstraints{}));
}

TEST(Planning, collect_random) {
    std::mt19937 gen(1337);
    WorldState world_state;
    FieldDimensions field_dimensions;

    int failure_count = 0;

    for (int i = 0; i < 500; i++) {
        world_state.ball.position =
            Point{TestingUtils::random(&gen, -1.5, 1.5), TestingUtils::random(&gen, 2.0, 4.0)};
        world_state.ball.velocity =
            Point{TestingUtils::random(&gen, -.3, .3), TestingUtils::random(&gen, -1.0, 0.1)};
        world_state.ball.timestamp = RJ::now();
        std::vector<std::shared_ptr<Shape>> obstacles;
        int num_obstacles = TestingUtils::random(&gen, 2, 5);
        for (int j = 0; j < num_obstacles; j++) {
            obstacles.push_back(std::make_shared<Circle>(
                Point{TestingUtils::random(&gen, -2.0, 2.0), TestingUtils::random(&gen, 0.5, 1.5)},
                .2));
        }
        PlayState play_state =
            PlayState::playing();  // Some planners now return no trajectory in halt
        PlanRequest request{RobotInstant{{}, {}, RJ::now()},
                            MotionCommand{"collect"},
                            RobotConstraints{},
                            obstacles,
                            {},
                            0,
                            &world_state,
                            play_state,
                            field_dimensions,
                            planning_params(),
                            2,
                            nullptr};
        CollectPathPlanner planner;
        Trajectory path = planner.plan(std::move(request));

        if (path.empty()) {
            failure_count++;
            continue;
        }

        EXPECT_TRUE(check_trajectory_continuous(path, RobotConstraints{}));
    }

    EXPECT_LT(failure_count, 50) << "Failure rate should be below 10 percent for collect";
}

TEST(Planning, settle_basic) {
    WorldState world_state;
    FieldDimensions field_dimensions;
    world_state.ball.position = Point{1, 1};
    world_state.ball.velocity = Point{-1, -1.5};
    world_state.ball.timestamp = RJ::now();
    std::vector<std::shared_ptr<Shape>> obstacles;
    obstacles.push_back(std::make_shared<Circle>(Point{.5, .5}, .2));
    PlayState play_state = PlayState::playing();  // Some planners now return no trajectory in halt
    PlanRequest request{RobotInstant{{}, {}, RJ::now()},
                        MotionCommand{"settle"},
                        RobotConstraints{},
                        obstacles,
                        {},
                        0,
                        &world_state,
                        play_state,
                        field_dimensions,
                        planning_params(),
                        2,
                        nullptr};
    SettlePathPlanner planner;
    Trajectory path = planner.plan(std::move(request));
    EXPECT_TRUE(check_trajectory_continuous(path, RobotConstraints{}));
}

TEST(Planning, settle_pointless_obs) {
    WorldState world_state;
    FieldDimensions field_dimensions;
    // Use some initial velocity, settle doesn't always work for non-moving
    // balls
    world_state.ball.position = Point{1, 3};
    world_state.ball.velocity = Point{-.1, -1};
    world_state.ball.timestamp = RJ::now();
    std::vector<std::shared_ptr<Shape>> obstacles;
    obstacles.push_back(std::make_shared<Circle>(Point{-1, 1.0}, .2));
    PlayState play_state = PlayState::playing();  // Some planners now return no trajectory in halt
    PlanRequest request{RobotInstant{{}, {}, RJ::now()},
                        MotionCommand{"settle"},
                        RobotConstraints{},
                        obstacles,
                        {},
                        0,
                        &world_state,
                        play_state,
                        field_dimensions,
                        planning_params(),
                        2,
                        nullptr};
    SettlePathPlanner planner;
    Trajectory path = planner.plan(std::move(request));
    ASSERT_TRUE(!path.empty());
    EXPECT_TRUE(check_trajectory_continuous(path, RobotConstraints{}));
}

TEST(Planning, settle_random) {
    std::mt19937 gen(1337);
    WorldState world_state;
    FieldDimensions field_dimensions;

    int failure_count = 0;

    for (int i = 0; i < 500; i++) {
        world_state.ball.position =
            Point{TestingUtils::random(&gen, -1.5, 1.5), TestingUtils::random(&gen, 3.0, 4.0)};
        world_state.ball.velocity =
            Point{TestingUtils::random(&gen, -.3, .3), TestingUtils::random(&gen, -2.0, -1.0)};
        world_state.ball.timestamp = RJ::now();
        std::vector<std::shared_ptr<Shape>> obstacles;
        int num_obstacles = TestingUtils::random(&gen, 0, 3);
        for (int j = 0; j < num_obstacles; j++) {
            obstacles.push_back(std::make_shared<Circle>(
                Point{TestingUtils::random(&gen, -2.0, 2.0), TestingUtils::random(&gen, .5, 1.5)},
                .2));
        }
        PlayState play_state =
            PlayState::playing();  // Some planners now return no trajectory in halt
        PlanRequest request{RobotInstant{{}, {}, RJ::now()},
                            MotionCommand{"settle"},
                            RobotConstraints{},
                            obstacles,
                            {},
                            0,
                            &world_state,
                            play_state,
                            field_dimensions,
                            planning_params(),
                            2,
                            nullptr};
        SettlePathPlanner planner;
        Trajectory path = planner.plan(std::move(request));

        if (path.empty()) {
            failure_count++;
            continue;
        }

        EXPECT_TRUE(check_trajectory_continuous(path, RobotConstraints{}));
    }

    EXPECT_LT(failure_count, 100) << "Failure rate should be <20 percent for settle";
}

// todo: test Intercept, LineKick, WorldVel, EscapeObstacle
