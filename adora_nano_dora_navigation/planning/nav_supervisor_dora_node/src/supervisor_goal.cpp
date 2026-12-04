#include "supervisor_goal.hpp"

#include <cmath>

namespace
{
double NormalizeAngle(double angle)
{
  constexpr double kPi = 3.14159265358979323846;
  while (angle > kPi) angle -= 2.0 * kPi;
  while (angle <= -kPi) angle += 2.0 * kPi;
  return angle;
}
}

SupervisorGoalResult CheckSupervisorGoal(
  const SupervisorPose2D & pose, const SupervisorPose2D & goal,
  const SupervisorGoalTolerance & tolerance)
{
  SupervisorGoalResult result;
  result.position_error = std::hypot(goal.x - pose.x, goal.y - pose.y);
  result.yaw_error = std::abs(NormalizeAngle(goal.yaw - pose.yaw));
  result.position_reached = result.position_error <= tolerance.position;
  result.yaw_reached = result.yaw_error <= tolerance.yaw;
  result.reached = result.position_reached && result.yaw_reached;
  return result;
}

bool ShouldForwardLocalCommand(const std::string & nav_state, bool terminal_latched)
{
  return nav_state == "RUNNING" && !terminal_latched;
}

bool ShouldPublishStopCommand(bool have_goal, bool motion_allowed)
{
  return have_goal && !motion_allowed;
}

GoalArrivalStability::GoalArrivalStability(int64_t dwell_ms)
  : dwell_ms_(dwell_ms)
{
  if (dwell_ms_ < 0)
  {
    dwell_ms_ = 0;
  }
}

bool GoalArrivalStability::update(
  bool pose_reached, bool local_goal_reached, int64_t now_ms)
{
  if (!pose_reached || !local_goal_reached)
  {
    reset();
    return false;
  }
  if (!stable_since_ms_ || now_ms < *stable_since_ms_)
  {
    stable_since_ms_ = now_ms;
  }
  return now_ms - *stable_since_ms_ >= dwell_ms_;
}

void GoalArrivalStability::reset()
{
  stable_since_ms_.reset();
}
