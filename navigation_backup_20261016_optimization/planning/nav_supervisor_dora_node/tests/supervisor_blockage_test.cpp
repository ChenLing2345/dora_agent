#include "supervisor_blockage.hpp"

#include <cassert>

int main()
{
  const auto clear = EvaluateSupervisorBlockage(false, "", 0, 0, 3, 5000);
  assert(clear.state == "RUNNING");
  assert(!clear.request_replan);

  const auto paused = EvaluateSupervisorBlockage(
    true, "collision_ahead", 700, 0, 3, 5000);
  assert(paused.state == "PAUSED_OBSTACLE");
  assert(paused.reason == "collision_ahead");
  assert(paused.request_replan);

  const auto waiting_after_attempts = EvaluateSupervisorBlockage(
    true, "collision_ahead", 4000, 3, 3, 5000);
  assert(waiting_after_attempts.state == "PAUSED_OBSTACLE");
  assert(!waiting_after_attempts.request_replan);

  const auto retry_after_timeout = EvaluateSupervisorBlockage(
    true, "collision_ahead", 5000, 3, 3, 5000);
  assert(retry_after_timeout.state == "PAUSED_OBSTACLE");
  assert(retry_after_timeout.reason == "collision_ahead");
  assert(retry_after_timeout.request_replan);
}
