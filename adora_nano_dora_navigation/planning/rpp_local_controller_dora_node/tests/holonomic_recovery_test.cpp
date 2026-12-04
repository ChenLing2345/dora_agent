#include "nav2_rpp_port/holonomic_recovery.hpp"
#include <cmath>
#include <cstdlib>
#include <iostream>

using namespace nav2_rpp_port;

void Require(bool condition, const char *message) {
  if (!condition) { std::cerr << message << std::endl; std::exit(1); }
}

int main() {
  RotationRecoveryGate gate(1500);
  Require(!gate.update("collision_ahead", 1000),
          "predicted path blockage must never trigger translation recovery");
  Require(!gate.update("rotation_blocked", 1100),
          "one blocked rotation sample must not trigger recovery");
  Require(!gate.update("rotation_blocked", 2400),
          "rotation must remain blocked for the full delay");
  Require(gate.update("rotation_blocked", 2600),
          "persistent rotation blockage can trigger recovery");
  Require(!gate.update("rpp_selected", 2700),
          "normal path following must reset the rotation gate");
  Require(!gate.update("terminal_rotation_blocked", 2800),
          "terminal yaw blockage also requires persistence");

  CostmapConfig circle_config;
  circle_config.use_circular_footprint = true;
  circle_config.robot_radius = 0.38;
  circle_config.safety_margin = 0.02;
  RollingCostmap circle(circle_config);
  CostmapConfig rectangle_config = circle_config;
  rectangle_config.use_circular_footprint = false;
  rectangle_config.footprint_half_length = 0.185;
  rectangle_config.footprint_half_width = 0.325;
  RollingCostmap rectangle(rectangle_config);

  circle.insertScanPoints({{0.31, 0.0}});
  rectangle.insertScanPoints({{0.31, 0.0}});
  Require(!circle.trajectoryCollisionFree({Pose2D{}}),
          "40 cm circle should block this point4-like position");
  Require(rectangle.trajectoryCollisionFree({Pose2D{}}),
          "actual rectangular footprint must still be free");
  Require(RotationSweepClear(rectangle, 0.2),
          "a small safe rotation should be allowed without translation");
  Require(!RotationSweepClear(rectangle, 1.57),
          "a large rotation must check the full swept rectangle");

  HolonomicRecovery recovery({0.12, 0.025, 0.025, 3, 8000});
  const auto first = recovery.compute({0.0, 0.0, 0.0}, 1000, circle, rectangle);
  Require(first.active && first.command.vx < 0.0 && first.command.vy == 0.0,
          "front obstacle should select a checked reverse step");
  Require(first.attempts == 1, "recovery must count the attempt");
  const auto finish = recovery.compute({-0.109, 0.0, 0.0}, 6000,
                                       circle, rectangle);
  Require(!finish.active && finish.reason == "recovery_step_complete",
          "a measured displacement must end the recovery step");

  recovery.reset();
  const auto again = recovery.compute({0.0, 0.0, 0.0}, 1000,
                                      circle, rectangle);
  Require(again.active, "a new goal can start recovery again");
  rectangle.insertScanPoints({{0.31, 0.0}, {-0.25, 0.0},
                              {0.0, 0.38}, {0.0, -0.38}});
  const auto changed = recovery.compute({0.0, 0.0, 0.0}, 1100,
                                        circle, rectangle);
  Require(!changed.active && changed.command.vx == 0.0 &&
              changed.reason == "recovery_path_blocked",
          "a newly blocked reverse path must immediately stop");

  rectangle.insertScanPoints({{0.10, 0.0}});
  recovery.reset();
  const auto unsafe = recovery.compute({0.0, 0.0, 0.0}, 1000,
                                       circle, rectangle);
  Require(!unsafe.active && unsafe.reason ==
              "recovery_unsafe_current_footprint",
          "a collision inside the actual footprint must never trigger motion");

  rectangle.insertScanPoints({{0.31, 0.0}});
  HolonomicRecovery limited({0.12, 0.025, 0.025, 1, 8000});
  Require(limited.compute({0.0, 0.0, 0.0}, 1000, circle, rectangle).active,
          "the single allowed recovery attempt should start");
  limited.compute({-0.109, 0.0, 0.0}, 6000, circle, rectangle);
  const auto exhausted = limited.compute({-0.109, 0.0, 0.0}, 6100,
                                         circle, rectangle);
  Require(!exhausted.active && exhausted.reason == "recovery_exhausted",
          "recovery must stop after its configured attempt budget");
}
