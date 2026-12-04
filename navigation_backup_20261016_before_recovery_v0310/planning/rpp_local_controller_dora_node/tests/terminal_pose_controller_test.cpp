#include "nav2_rpp_port/terminal_pose_controller.hpp"
#include <cstdlib>
#include <iostream>

using namespace nav2_rpp_port;

namespace {
void Require(bool condition, const char *message) {
  if (!condition) {
    std::cerr << message << std::endl;
    std::exit(1);
  }
}
}

int main() {
  TerminalPoseConfig config;
  config.goal_tolerance = 0.03;
  config.alignment_release_tolerance = 0.04;
  config.max_angular_speed = 0.12;
  config.angular_gain = 0.60;
  config.approach_radius = 0.10;
  config.collision_radius = 0.18;
  TerminalPoseController controller(config);
  const Pose2D goal{0.0, 0.0, 0.0};

  const auto outside = controller.compute(Pose2D{-0.11, 0.0, 0.0}, goal, {});
  Require(!outside.active, "controller must not replace RPP outside 10 cm");

  const auto approach = controller.compute(Pose2D{-0.04, 0.0, 0.0}, goal, {});
  Require(approach.active && approach.valid,
          "4 cm grid-path gap must use precision control");
  Require(approach.mode == "TERMINAL_TRANSLATE" && approach.command.vx > 0.0 &&
              approach.command.vy == 0.0 && approach.command.wz == 0.0,
          "precision control must continue toward the exact goal");

  const auto reached = controller.compute(Pose2D{-0.02, 0.0, 0.01}, goal, {});
  Require(reached.active && reached.valid && reached.reached,
          "pose inside position and yaw tolerances must be reached");

  TerminalPoseConfig precise_config = config;
  precise_config.goal_tolerance = 0.038;
  precise_config.alignment_release_tolerance = 0.048;
  TerminalPoseController precise_controller(precise_config);
  const auto exact_limit = precise_controller.compute(
      Pose2D{-0.038, 0.0, 0.0}, goal, {ObstaclePoint{0.05, 0.0}});
  Require(exact_limit.reached && exact_limit.valid &&
              exact_limit.command.vx == 0.0 && exact_limit.command.wz == 0.0,
          "a stationary pose at 3.8 cm must succeed even with a nearby scan point");
  const auto outside_limit = precise_controller.compute(
      Pose2D{-0.0381, 0.0, 0.0}, goal, {});
  Require(!outside_limit.reached && outside_limit.mode == "TERMINAL_TRANSLATE",
          "a pose beyond 3.8 cm must still approach the exact goal");

  TerminalPoseController jitter_controller(config);
  const auto alignment_started =
      jitter_controller.compute(Pose2D{-0.02, 0.0, -1.0}, goal, {});
  Require(alignment_started.mode == "ALIGN_GOAL" &&
              alignment_started.command.wz > 0.0,
          "entering goal tolerance must start final-yaw alignment");
  Require(alignment_started.command.wz <= 0.12,
          "final-yaw alignment must respect its low-speed limit");
  const auto alignment_jittered =
      jitter_controller.compute(Pose2D{-0.035, 0.0, -1.0}, goal, {});
  Require(alignment_jittered.mode == "ALIGN_GOAL" &&
              alignment_jittered.command.wz > 0.0,
          "small position jitter must not leave final-yaw alignment");
  const auto alignment_drifted =
      jitter_controller.compute(Pose2D{-0.06, 0.0, 0.0}, goal, {});
  Require(!alignment_drifted.reached &&
              alignment_drifted.mode == "TERMINAL_TRANSLATE",
          "yaw alignment drift beyond hysteresis must re-approach the goal");

  TerminalPoseController strict_reached_controller(config);
  strict_reached_controller.compute(Pose2D{-0.02, 0.0, -1.0}, goal, {});
  const auto yaw_aligned_but_position_wrong =
      strict_reached_controller.compute(Pose2D{-0.035, 0.0, 0.0}, goal, {});
  Require(!yaw_aligned_but_position_wrong.reached &&
              yaw_aligned_but_position_wrong.mode == "TERMINAL_TRANSLATE" &&
              yaw_aligned_but_position_wrong.command.vx > 0.0,
          "aligned yaw with position drift must resume position correction");
  const auto alignment_released =
      jitter_controller.compute(Pose2D{0.09, 0.02, -1.0}, goal, {});
  Require(alignment_released.mode == "TERMINAL_TRANSLATE" &&
              alignment_released.command.vx < 0.0 &&
              alignment_released.command.wz == 0.0,
          "position error beyond hysteresis must translate without changing yaw");

  TerminalPoseController sideways_controller(config);
  const auto sideways =
      sideways_controller.compute(Pose2D{0.0, -0.04, 0.0}, goal, {});
  Require(sideways.active && sideways.valid &&
              sideways.mode == "TERMINAL_TRANSLATE" &&
              sideways.command.vx == 0.0 && sideways.command.vy > 0.0 &&
              sideways.command.wz == 0.0,
          "lateral goal correction must strafe without turning");
  TerminalPoseController reverse_controller(config);
  const auto reverse =
      reverse_controller.compute(Pose2D{0.04, 0.0, 0.0}, goal, {});
  Require(reverse.active && reverse.valid && reverse.command.vx < 0.0 &&
              reverse.command.vy == 0.0 && reverse.command.wz == 0.0,
          "goal behind chassis must use bounded reverse translation");
  const auto sideways_blocked = sideways_controller.compute(
      Pose2D{0.0, -0.04, 0.0}, goal, {ObstaclePoint{0.0, 0.19}});
  Require(!sideways_blocked.valid && sideways_blocked.mode == "BLOCKED" &&
              sideways_blocked.command.vy == 0.0 &&
              !sideways_blocked.blocked_rotation,
          "lateral correction must stop at the collision envelope");

  TerminalPoseController obstacle_controller(config);
  const auto blocked = obstacle_controller.compute(
      Pose2D{-0.04, 0.0, 0.0}, goal, {ObstaclePoint{0.19, 0.0}});
  Require(blocked.active && !blocked.valid && blocked.mode == "BLOCKED",
          "an obstacle inside the 18 cm swept radius must stop motion");
  Require(blocked.reason == "terminal_collision",
          "collision stop must expose a non-latched reason");

  const auto recovered =
      obstacle_controller.compute(Pose2D{-0.04, 0.0, 0.0}, goal, {});
  Require(recovered.valid && recovered.command.vx > 0.0,
          "a clear scan must recover without restarting the controller");

  TerminalPoseConfig rectangular_config = config;
  rectangular_config.collision_radius = 0.33;
  rectangular_config.footprint_half_length = 0.185;
  rectangular_config.footprint_half_width = 0.30;
  rectangular_config.safety_margin = 0.03;
  TerminalPoseController rectangular_controller(rectangular_config);
  const auto front_clear = rectangular_controller.compute(
      Pose2D{-0.04, 0.0, 0.0}, goal, {ObstaclePoint{0.25, 0.0}});
  Require(front_clear.valid,
          "rectangular footprint must not apply the 30 cm half-width ahead");

  TerminalPoseConfig point4_config = config;
  point4_config.approach_radius = 0.15;
  point4_config.collision_radius = 0.40;
  point4_config.footprint_half_length = 0.185;
  point4_config.footprint_half_width = 0.325;
  point4_config.safety_margin = 0.02;
  point4_config.use_circular_footprint = false;
  TerminalPoseController point4_controller(point4_config);
  const auto point4_approach = point4_controller.compute(
      Pose2D{-0.105, 0.0, 0.0}, goal, {ObstaclePoint{0.315, 0.0}});
  Require(point4_approach.active && point4_approach.valid &&
              point4_approach.mode == "TERMINAL_TRANSLATE" &&
              point4_approach.command.vx > 0.0,
          "point4 must bridge the 10.5 cm planner projection with a clear rectangle");
  TerminalPoseController point4_rotation_controller(point4_config);
  const auto swept_blocked = point4_rotation_controller.compute(
      Pose2D{-0.02, 0.0, 0.0}, Pose2D{0.0, 0.0, -1.0},
      {ObstaclePoint{0.25, 0.28}});
  Require(!swept_blocked.valid && swept_blocked.mode == "BLOCKED" &&
              swept_blocked.command.wz == 0.0 && swept_blocked.blocked_rotation,
          "rectangular yaw alignment must check the swept footprint");

  TerminalPoseConfig circular_config = config;
  circular_config.collision_radius = 0.40;
  circular_config.footprint_half_length = 0.185;
  circular_config.footprint_half_width = 0.325;
  circular_config.use_circular_footprint = true;
  TerminalPoseController circular_controller(circular_config);
  const auto circle_blocked = circular_controller.compute(
      Pose2D{-0.04, 0.0, 0.0}, goal, {ObstaclePoint{0.39, 0.0}});
  Require(!circle_blocked.valid && circle_blocked.mode == "BLOCKED",
          "circular mode must override the retained self-filter rectangle");
}
