#include "nav2_rpp_port/holonomic_recovery.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace nav2_rpp_port {
namespace {
Trajectory StraightTrajectory(double x, double y) {
  Trajectory out;
  const double length = std::hypot(x, y);
  const int samples = std::max(1, static_cast<int>(std::ceil(length / 0.01)));
  for (int i = 0; i <= samples; ++i) {
    const double fraction = static_cast<double>(i) / samples;
    out.push_back({fraction * x, fraction * y, 0.0});
  }
  return out;
}
}  // namespace

bool RotationSweepClear(const RollingCostmap &rectangular_costmap,
                        double heading_error) {
  if (!std::isfinite(heading_error)) return false;
  Trajectory sweep;
  const int samples = std::max(1, static_cast<int>(
      std::ceil(std::abs(heading_error) / 0.025)));
  for (int i = 0; i <= samples; ++i) {
    sweep.push_back({0.0, 0.0, heading_error * i / samples});
  }
  return rectangular_costmap.trajectoryCollisionFree(sweep);
}

bool RotationRecoveryGate::update(const std::string &reason, int64_t now_ms) {
  if (reason != "rotation_blocked" &&
      reason != "terminal_rotation_blocked") {
    reset();
    return false;
  }
  if (blocked_since_ms_ == 0) blocked_since_ms_ = now_ms;
  return now_ms - blocked_since_ms_ >= delay_ms_;
}

HolonomicRecovery::HolonomicRecovery(RecoveryConfig config) : config_(config) {}

void HolonomicRecovery::reset() {
  active_ = false;
  attempts_ = 0;
  started_ms_ = 0;
  target_ = {};
}

RecoveryResult HolonomicRecovery::compute(
    const Pose2D &pose, int64_t now_ms,
    const RollingCostmap &circular_costmap,
    const RollingCostmap &rectangular_costmap) {
  RecoveryResult result;
  result.attempts = attempts_;
  if (!finite(pose) || !rectangular_costmap.trajectoryCollisionFree({Pose2D{}})) {
    active_ = false;
    result.reason = "recovery_unsafe_current_footprint";
    return result;
  }

  if (active_) {
    const double dx = target_.x - pose.x;
    const double dy = target_.y - pose.y;
    const double remaining = std::hypot(dx, dy);
    if (remaining <= 0.012) {
      active_ = false;
      result.reason = "recovery_step_complete";
      return result;
    }
    if (now_ms - started_ms_ > config_.max_step_ms) {
      active_ = false;
      result.reason = "recovery_no_progress";
      return result;
    }
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    const double local_x = c * dx + s * dy;
    const double local_y = -s * dx + c * dy;
    if (!rectangular_costmap.trajectoryCollisionFree(
            StraightTrajectory(local_x, local_y))) {
      active_ = false;
      result.reason = "recovery_path_blocked";
      return result;
    }
    result.active = true;
    result.reason = "recovery_translate";
    result.command = {config_.speed_mps * local_x / remaining,
                      config_.speed_mps * local_y / remaining, 0.0};
    return result;
  }

  if (attempts_ >= config_.max_attempts) {
    result.reason = "recovery_exhausted";
    return result;
  }

  // Prefer backing or strafing away from the obstacle. The chosen direction
  // must increase the minimum obstacle distance and have a clear swept path.
  constexpr double diagonal = 0.7071067811865476;
  const std::array<std::array<double, 2>, 8> directions{{
      {{-1.0, 0.0}}, {{0.0, 1.0}}, {{0.0, -1.0}},
      {{-diagonal, diagonal}}, {{-diagonal, -diagonal}},
      {{1.0, 0.0}}, {{diagonal, diagonal}}, {{diagonal, -diagonal}}}};
  const double initial_clearance = circular_costmap.clearanceAt(0.0, 0.0);
  double best_gain = -std::numeric_limits<double>::infinity();
  std::array<double, 2> best{{0.0, 0.0}};
  for (const auto &direction : directions) {
    const double x = config_.step_m * direction[0];
    const double y = config_.step_m * direction[1];
    if (!rectangular_costmap.trajectoryCollisionFree(StraightTrajectory(x, y))) {
      continue;
    }
    const double gain = circular_costmap.clearanceAt(x, y) - initial_clearance;
    if (gain >= config_.minimum_clearance_gain_m && gain > best_gain) {
      best_gain = gain;
      best = direction;
    }
  }
  if (!std::isfinite(best_gain)) {
    result.reason = "recovery_no_safe_translation";
    return result;
  }

  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  target_ = {pose.x + config_.step_m * (c * best[0] - s * best[1]),
             pose.y + config_.step_m * (s * best[0] + c * best[1]), pose.yaw};
  active_ = true;
  started_ms_ = now_ms;
  ++attempts_;
  result.active = true;
  result.attempts = attempts_;
  result.reason = "recovery_translate";
  result.command = {config_.speed_mps * best[0],
                    config_.speed_mps * best[1], 0.0};
  return result;
}

}  // namespace nav2_rpp_port
