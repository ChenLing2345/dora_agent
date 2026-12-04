#pragma once

#include <cstdint>
#include <optional>
#include <string>

struct SupervisorPose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct SupervisorGoalTolerance
{
  double position{0.08};
  double yaw{0.12};
};

struct SupervisorGoalResult
{
  double position_error{0.0};
  double yaw_error{0.0};
  bool position_reached{false};
  bool yaw_reached{false};
  bool reached{false};
};

SupervisorGoalResult CheckSupervisorGoal(
  const SupervisorPose2D & pose, const SupervisorPose2D & goal,
  const SupervisorGoalTolerance & tolerance);

bool ShouldForwardLocalCommand(const std::string & nav_state, bool terminal_latched);
bool ShouldPublishStopCommand(bool have_goal, bool motion_allowed);

class GoalArrivalStability
{
public:
  explicit GoalArrivalStability(int64_t dwell_ms);
  bool update(bool pose_reached, bool local_goal_reached, int64_t now_ms);
  void reset();

private:
  int64_t dwell_ms_{0};
  std::optional<int64_t> stable_since_ms_;
};
