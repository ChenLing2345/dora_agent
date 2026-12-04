#include "nav2_rpp_port/terminal_pose_controller.hpp"
#include <algorithm>
#include <cmath>

namespace nav2_rpp_port {

TerminalPoseController::TerminalPoseController(TerminalPoseConfig config)
    : config_(config) {}

TerminalPoseResult TerminalPoseController::compute(
    const Pose2D &current, const Pose2D &goal,
    const std::vector<ObstaclePoint> &obstacles) {
  TerminalPoseResult out;
  const double dx = goal.x - current.x;
  const double dy = goal.y - current.y;
  const double position_error = std::hypot(dx, dy);
  if (position_error > config_.approach_radius) {
    final_yaw_alignment_latched_ = false;
    return out;
  }

  const double yaw_error = normalizeAngle(goal.yaw - current.yaw);
  out.active = true;
  if (position_error <= config_.goal_tolerance &&
      std::abs(yaw_error) <= config_.yaw_tolerance) {
    // No motion is requested at the goal; nearby scan points must not turn
    // an already reached, stationary pose into a collision failure.
    out.valid = true;
    out.reached = true;
    out.mode = "GOAL_REACHED";
    out.reason = "position_and_yaw_reached";
    return out;
  }

  if (final_yaw_alignment_latched_ &&
      (position_error > config_.alignment_release_tolerance ||
       (position_error > config_.goal_tolerance &&
        std::abs(yaw_error) <= config_.yaw_tolerance))) {
    final_yaw_alignment_latched_ = false;
  }
  if (position_error <= config_.goal_tolerance) {
    final_yaw_alignment_latched_ = true;
  }

  if (final_yaw_alignment_latched_) {
    if (!hasMinimumClearance(Trajectory{Pose2D{}}, obstacles)) {
      out.mode = "BLOCKED";
      out.reason = "terminal_collision";
      return out;
    }
    out.valid = true;
    out.mode = "ALIGN_GOAL";
    out.reason = "align_goal_yaw";
    out.command.wz = std::clamp(config_.angular_gain * yaw_error,
                                -config_.max_angular_speed,
                                config_.max_angular_speed);
    return out;
  }

  const double c = std::cos(current.yaw);
  const double s = std::sin(current.yaw);
  const double local_x = c * dx + s * dy;
  const double local_y = -s * dx + c * dy;
  const double bearing = std::atan2(local_y, local_x);
  out.valid = true;
  if (std::abs(bearing) > config_.bearing_tolerance) {
    out.mode = "TERMINAL_ROTATE";
    out.reason = "rotate_to_terminal_goal";
    out.command.wz = std::clamp(config_.angular_gain * bearing,
                                -config_.max_angular_speed,
                                config_.max_angular_speed);
  } else {
    out.mode = "TERMINAL_APPROACH";
    out.reason = "approach_exact_goal";
    out.command.vx = config_.linear_speed;
    out.command.wz = std::clamp(config_.angular_gain * bearing,
                                -config_.max_angular_speed,
                                config_.max_angular_speed);
  }

  Trajectory trajectory;
  Pose2D simulated{};
  for (double t = 0.0; t <= config_.collision_horizon;
       t += config_.collision_dt) {
    trajectory.push_back(simulated);
    simulated.yaw = normalizeAngle(simulated.yaw +
        out.command.wz * config_.collision_dt);
    simulated.x += out.command.vx * std::cos(simulated.yaw) *
                   config_.collision_dt;
    simulated.y += out.command.vx * std::sin(simulated.yaw) *
                   config_.collision_dt;
  }
  if (!hasMinimumClearance(trajectory, obstacles)) {
    out.valid = false;
    out.command = {};
    out.mode = "BLOCKED";
    out.reason = "terminal_collision";
  }
  return out;
}

bool TerminalPoseController::hasMinimumClearance(
    const Trajectory &trajectory,
    const std::vector<ObstaclePoint> &obstacles) const {
  for (const auto &pose : trajectory) {
    const double c = std::cos(pose.yaw);
    const double s = std::sin(pose.yaw);
    for (const auto &obstacle : obstacles) {
      const double dx = obstacle.x - pose.x;
      const double dy = obstacle.y - pose.y;
      const double local_x = c * dx + s * dy;
      const double local_y = -s * dx + c * dy;
      if (!config_.use_circular_footprint &&
          config_.footprint_half_length > 0.0 &&
          config_.footprint_half_width > 0.0) {
        if (std::abs(local_x) <= config_.footprint_half_length +
                                     config_.safety_margin &&
            std::abs(local_y) <= config_.footprint_half_width +
                                     config_.safety_margin) {
          return false;
        }
        continue;
      }
      const double center_distance = std::hypot(local_x, local_y);
      if (center_distance + 1e-9 < config_.collision_radius) return false;
    }
  }
  return true;
}

}  // namespace nav2_rpp_port
