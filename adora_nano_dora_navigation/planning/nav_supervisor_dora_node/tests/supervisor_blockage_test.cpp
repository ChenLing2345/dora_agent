#include "supervisor_blockage.hpp"

#include <cstdlib>
#include <iostream>

namespace {
void Require(bool condition, const char *message) {
  if (!condition) {
    std::cerr << message << std::endl;
    std::exit(1);
  }
}
}

int main()
{
  const auto clear = EvaluateSupervisorBlockage(false, "", 0, 0, 3, 5000);
  Require(clear.state == "RUNNING", "clear path must run");
  Require(!clear.request_replan, "clear path must not replan");

  const auto paused = EvaluateSupervisorBlockage(
    true, "collision_ahead", 700, 0, 3, 5000);
  Require(paused.state == "PAUSED_OBSTACLE", "temporary obstacle must pause");
  Require(paused.reason == "collision_ahead", "pause must report local reason");
  Require(paused.request_replan, "temporary obstacle must request a replan");

  const auto waiting_after_attempts = EvaluateSupervisorBlockage(
    true, "collision_ahead", 4000, 3, 3, 5000);
  Require(waiting_after_attempts.state == "PAUSED_OBSTACLE",
          "blocked goal must wait until timeout");
  Require(!waiting_after_attempts.request_replan,
          "maximum attempts must prevent further replans");

  const auto blocked_after_timeout = EvaluateSupervisorBlockage(
    true, "collision_ahead", 5000, 3, 3, 5000);
  Require(blocked_after_timeout.state == "BLOCKED",
          "persistent obstacle after maximum replans must be terminal");
  Require(blocked_after_timeout.reason == "collision_ahead",
          "terminal obstacle must report local reason");
  Require(!blocked_after_timeout.request_replan,
          "terminal obstacle must stop replanning");
}
