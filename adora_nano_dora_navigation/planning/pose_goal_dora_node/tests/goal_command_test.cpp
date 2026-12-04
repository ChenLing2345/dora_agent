#include "pose_goal/goal_command.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

int main() {
  assert(!pose_goal::ShouldEmitGoal(true, false));
  assert(pose_goal::ShouldEmitGoal(true, true));
  assert(pose_goal::ShouldEmitGoal(false, false));

  const auto valid = pose_goal::ParseGoalCommand(
      R"({"id":"point1","x":2.031385,"y":0.142555,"yaw":-1.553478})");
  assert(valid.has_value());
  assert(valid->id == "point1");
  assert(std::abs(valid->x - 2.031385) < 1e-9);
  assert(std::abs(valid->y - 0.142555) < 1e-9);
  assert(std::abs(valid->yaw + 1.553478) < 1e-9);

  assert(!pose_goal::ParseGoalCommand(R"({"id":"point1","x":1,"y":2})"));
  assert(!pose_goal::ParseGoalCommand(R"({"id":"","x":1,"y":2,"yaw":0})"));
  assert(!pose_goal::ParseGoalCommand(R"({"id":"p","x":"nan","y":2,"yaw":0})"));
  assert(!pose_goal::ParseGoalCommand("not-json"));

  const auto same = pose_goal::ParseGoalCommand(
      R"({"id":"point1","x":2.031385,"y":0.142555,"yaw":-1.553478})");
  const auto changed = pose_goal::ParseGoalCommand(
      R"({"id":"point2","x":3.600299,"y":-0.408334,"yaw":-0.085406})");
  assert(valid->SameTarget(*same));
  assert(!valid->SameTarget(*changed));

  pose_goal::DynamicGoalState state;
  assert(state.accept(*valid));
  assert(state.has_goal());
  state.cancel();
  assert(!state.has_goal());
  state.cancel();
  assert(!state.has_goal());
  const auto repeated_coordinates = pose_goal::ParseGoalCommand(
      R"({"id":"point1-new-id","x":2.031385,"y":0.142555,"yaw":-1.553478})");
  assert(state.accept(*repeated_coordinates));
  assert(state.has_goal());
  assert(state.goal()->id == "point1-new-id");

  std::cout << "goal_command_test PASS\n";
}
