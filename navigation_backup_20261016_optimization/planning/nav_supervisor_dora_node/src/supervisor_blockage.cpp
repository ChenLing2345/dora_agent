#include "supervisor_blockage.hpp"

#include <algorithm>

SupervisorBlockageDecision EvaluateSupervisorBlockage(
  bool blocked, const std::string & local_reason,
  int64_t blocked_duration_ms, int replan_count,
  int max_replan_attempts, int blocked_timeout_ms)
{
  if (!blocked)
  {
    return {};
  }

  const int attempts = std::max(0, replan_count);
  const int maximum = std::max(0, max_replan_attempts);
  const int64_t duration = std::max<int64_t>(0, blocked_duration_ms);
  const int64_t timeout = std::max(0, blocked_timeout_ms);
  if (attempts >= maximum && duration >= timeout)
  {
    return {"PAUSED_OBSTACLE", local_reason, true};
  }

  return {"PAUSED_OBSTACLE", local_reason, attempts < maximum};
}
