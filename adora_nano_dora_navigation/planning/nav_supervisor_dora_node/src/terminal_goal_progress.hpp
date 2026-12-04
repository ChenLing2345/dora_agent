#pragma once

#include <cstdint>

struct TerminalGoalProgressConfig
{
  double position_improvement_m{0.01};
  double yaw_improvement_rad{0.05};
  int64_t timeout_ms{15000};
};

// Tracks improvement of goal error, rather than total distance driven. This
// prevents a near-goal oscillation from resetting the ordinary stall timer.
class TerminalGoalProgress
{
public:
  explicit TerminalGoalProgress(TerminalGoalProgressConfig config);
  void clear();
  bool stalled(double distance_m, double abs_yaw_error_rad, int64_t now_ms);

private:
  TerminalGoalProgressConfig config_;
  bool initialized_{false};
  double best_distance_m_{0.0};
  double best_yaw_error_rad_{0.0};
  int64_t last_improvement_ms_{0};
};
