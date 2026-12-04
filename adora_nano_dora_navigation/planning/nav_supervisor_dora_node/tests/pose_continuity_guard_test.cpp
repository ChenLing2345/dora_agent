#include "pose_continuity_guard.hpp"
#include <cmath>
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

int main() {
  PoseContinuityGuard guard({0.35, 0.70, 1500});
  Require(guard.update({2.02, 0.13, -1.08}, 1000).accepted,
          "first corrected pose must seed the continuity guard");

  const auto ordinary = guard.update({2.03, 0.14, -1.10}, 1100);
  Require(ordinary.accepted && !ordinary.jump_detected,
          "ordinary low-speed corrected motion must be accepted");

  const auto real_jump = guard.update({-0.04, -0.24, -0.52}, 1200);
  Require(real_jump.jump_detected && !real_jump.accepted,
          "the recorded point1-to-origin localization jump must be rejected");
  Require(real_jump.linear_delta > 2.0,
          "the reported linear jump must retain diagnostic magnitude");

  PoseContinuityGuard angle_wrap_guard({0.35, 0.70, 1500});
  Require(angle_wrap_guard.update({0.0, 0.0, 3.13}, 2000).accepted,
          "first wrapped-angle pose must seed the guard");
  const auto wrapped = angle_wrap_guard.update({0.01, 0.0, -3.13}, 2100);
  Require(wrapped.accepted && wrapped.angular_delta < 0.05,
          "pi angle wrapping must not be treated as a localization jump");

  PoseContinuityGuard slow_update_guard({0.35, 0.70, 1500});
  Require(slow_update_guard.update({0.0, 0.0, 0.0}, 3000).accepted,
          "first slow-update pose must seed the guard");
  const auto outside_window = slow_update_guard.update({0.50, 0.0, 0.0}, 5001);
  Require(outside_window.accepted && !outside_window.jump_detected,
          "a pose outside the continuity time window must establish a new baseline");
}
