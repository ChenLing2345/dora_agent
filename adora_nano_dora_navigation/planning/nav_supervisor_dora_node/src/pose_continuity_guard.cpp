#include "pose_continuity_guard.hpp"

#include <cmath>

namespace
{
double NormalizeAngle(double angle)
{
  constexpr double kPi = 3.14159265358979323846;
  while (angle > kPi) angle -= 2.0 * kPi;
  while (angle < -kPi) angle += 2.0 * kPi;
  return angle;
}
}

PoseContinuityGuard::PoseContinuityGuard(PoseContinuityConfig config)
  : config_(config)
{
}

PoseContinuityResult PoseContinuityGuard::update(
  const ContinuityPose2D &pose, int64_t stamp_ms)
{
  PoseContinuityResult result;
  if (!have_pose_ || stamp_ms <= last_stamp_ms_ ||
      stamp_ms - last_stamp_ms_ > config_.window_ms)
  {
    last_pose_ = pose;
    last_stamp_ms_ = stamp_ms;
    have_pose_ = true;
    result.accepted = true;
    return result;
  }

  result.linear_delta = std::hypot(pose.x - last_pose_.x, pose.y - last_pose_.y);
  result.angular_delta = std::abs(NormalizeAngle(pose.theta - last_pose_.theta));
  result.jump_detected = result.linear_delta > config_.max_linear_delta ||
                         result.angular_delta > config_.max_angular_delta;
  result.accepted = !result.jump_detected;
  if (result.accepted)
  {
    last_pose_ = pose;
    last_stamp_ms_ = stamp_ms;
  }
  return result;
}
