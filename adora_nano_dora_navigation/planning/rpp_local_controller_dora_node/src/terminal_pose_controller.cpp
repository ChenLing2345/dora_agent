#include "nav2_rpp_port/terminal_pose_controller.hpp"
#include <algorithm>
#include <cmath>

namespace nav2_rpp_port {

TerminalPoseController::TerminalPoseController(TerminalPoseConfig config)
    : config_(config) {}

void TerminalPoseController::reset() noexcept {
  final_yaw_alignment_latched_ = false;
  prealigned_ = false;
}

TerminalPoseResult TerminalPoseController::compute(
    const Pose2D &current, const Pose2D &goal,
    const std::vector<ObstaclePoint> &obstacles) {
  TerminalPoseResult out;
  const double dx = goal.x - current.x;
  const double dy = goal.y - current.y;
  const double position_error = std::hypot(dx, dy);
  const double outer_radius = std::max(config_.approach_radius,
                                       config_.prealign_radius);
  if (position_error > outer_radius) {
    final_yaw_alignment_latched_ = false;
    prealigned_ = false;
    return out;
  }

  const double yaw_error = normalizeAngle(goal.yaw - current.yaw);
  // Pre-align at a safe distance before the last, slow translation. Keep the
  // latch through small localization noise so the base does not turn/advance
  // on alternate ticks. A large yaw drift re-enters pre-alignment.
  if (config_.prealign_radius > 0.0 &&
      position_error > config_.goal_tolerance) {
    if (prealigned_ &&
        std::abs(yaw_error) > config_.prealign_release_yaw) {
      prealigned_ = false;
    }
    if (!prealigned_ &&
        std::abs(yaw_error) <= config_.prealign_yaw_tolerance) {
      prealigned_ = true;
    }
    if (!prealigned_) {
      out.active = true;
      const double wz = std::clamp(config_.angular_gain * yaw_error,
                                   -config_.max_angular_speed,
                                   config_.max_angular_speed);
      Trajectory rotation;
      for (double t = 0.0; t <= config_.collision_horizon;
           t += config_.collision_dt) {
        const double swept_yaw = std::copysign(
            std::min(std::abs(wz * t), std::abs(yaw_error)), yaw_error);
        rotation.push_back(Pose2D{0.0, 0.0, swept_yaw});
      }
      if (!hasMinimumClearance(rotation, obstacles, true)) {
        out.mode = "BLOCKED";
        out.reason = "prealign_collision";
        out.blocked_rotation = true;
        return out;
      }
      out.valid = true;
      out.mode = "PREALIGN_GOAL";
      out.reason = "face_goal_before_approach";
      out.command.wz = wz;
      return out;
    }
  }
  // After pre-alignment, keep this controller active through the whole final
  // approach. Returning to the path controller here makes it rotate toward
  // the goal bearing; that violates the final-yaw latch and causes left/right
  // oscillation. The Kiwi base can preserve yaw and translate directly.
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
    const double wz = std::clamp(config_.angular_gain * yaw_error,
                                 -config_.max_angular_speed,
                                 config_.max_angular_speed);
    Trajectory rotation;
    for (double t = 0.0; t <= config_.collision_horizon;
         t += config_.collision_dt) {
      const double swept_yaw = std::copysign(
          std::min(std::abs(wz * t), std::abs(yaw_error)), yaw_error);
      rotation.push_back(Pose2D{0.0, 0.0, swept_yaw});
    }
    if (!hasMinimumClearance(rotation, obstacles, true)) {
      out.mode = "BLOCKED";
      out.reason = "terminal_collision";
      out.blocked_rotation = true;
      return out;
    }
    out.valid = true;
    out.mode = "ALIGN_GOAL";
    out.reason = "align_goal_yaw";
    out.command.wz = wz;
    return out;
  }

  const double c = std::cos(current.yaw);
  const double s = std::sin(current.yaw);
  const double local_x = c * dx + s * dy;
  const double local_y = -s * dx + c * dy;
  out.valid = true;
  // The Kiwi chassis is holonomic. Correct the last centimetres with body
  // translation so a tiny XY drift cannot undo final yaw alignment.
  out.mode = "TERMINAL_TRANSLATE";
  out.reason = "translate_to_exact_goal";
  out.command.vx = config_.linear_speed * local_x / position_error;
  out.command.vy = config_.linear_speed * local_y / position_error;

  Trajectory trajectory;
  Pose2D simulated{};
  for (double t = 0.0; t <= config_.collision_horizon;
       t += config_.collision_dt) {
    trajectory.push_back(simulated);
    simulated.yaw = normalizeAngle(simulated.yaw +
        out.command.wz * config_.collision_dt);
    simulated.x += (out.command.vx * std::cos(simulated.yaw) -
                    out.command.vy * std::sin(simulated.yaw)) *
                   config_.collision_dt;
    simulated.y += (out.command.vx * std::sin(simulated.yaw) +
                    out.command.vy * std::cos(simulated.yaw)) *
                   config_.collision_dt;
  }
  if (!hasMinimumClearance(trajectory, obstacles, false)) {
    out.valid = false;
    out.command = {};
    out.mode = "BLOCKED";
    out.reason = "terminal_collision";
  }
  return out;
}

bool TerminalPoseController::hasMinimumClearance(
    const Trajectory &trajectory,
    const std::vector<ObstaclePoint> &obstacles,
    bool rotating) const {
  for (const auto &pose : trajectory) {
    const double c = std::cos(pose.yaw);
    const double s = std::sin(pose.yaw);
    for (const auto &obstacle : obstacles) {
      const double dx = obstacle.x - pose.x;
      const double dy = obstacle.y - pose.y;
      const double local_x = c * dx + s * dy;
      const double local_y = -s * dx + c * dy;
      if ((!config_.use_circular_footprint ||
           (rotating && config_.rotation_use_rectangular_footprint)) &&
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
