#include "terminal_goal_progress.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

TerminalGoalProgress::TerminalGoalProgress(TerminalGoalProgressConfig config)
  : config_(config)
{
  if (config_.position_improvement_m <= 0.0 ||
      config_.yaw_improvement_rad <= 0.0 || config_.timeout_ms <= 0)
  {
    throw std::invalid_argument("invalid terminal goal progress configuration");
  }
}

void TerminalGoalProgress::clear()
{
  initialized_ = false;
  best_distance_m_ = 0.0;
  best_yaw_error_rad_ = 0.0;
  last_improvement_ms_ = 0;
}

bool TerminalGoalProgress::stalled(
  double distance_m, double abs_yaw_error_rad, int64_t now_ms)
{
  if (!std::isfinite(distance_m) || !std::isfinite(abs_yaw_error_rad) ||
      distance_m < 0.0 || abs_yaw_error_rad < 0.0)
  {
    return false;
  }
  if (!initialized_)
  {
    initialized_ = true;
    best_distance_m_ = distance_m;
    best_yaw_error_rad_ = abs_yaw_error_rad;
    last_improvement_ms_ = now_ms;
    return false;
  }

  const bool position_improved =
    best_distance_m_ - distance_m >= config_.position_improvement_m;
  const bool yaw_improved =
    best_yaw_error_rad_ - abs_yaw_error_rad >= config_.yaw_improvement_rad;
  if (position_improved || yaw_improved)
  {
    best_distance_m_ = std::min(best_distance_m_, distance_m);
    best_yaw_error_rad_ = std::min(best_yaw_error_rad_, abs_yaw_error_rad);
    last_improvement_ms_ = now_ms;
    return false;
  }
  return now_ms - last_improvement_ms_ > config_.timeout_ms;
}
