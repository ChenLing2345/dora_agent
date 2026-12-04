#pragma once

#include <cstdint>
#include <string>

struct SupervisorBlockageDecision
{
  std::string state{"RUNNING"};
  std::string reason{"running"};
  bool request_replan{false};
};

SupervisorBlockageDecision EvaluateSupervisorBlockage(
  bool blocked, const std::string & local_reason,
  int64_t blocked_duration_ms, int replan_count,
  int max_replan_attempts, int blocked_timeout_ms);
