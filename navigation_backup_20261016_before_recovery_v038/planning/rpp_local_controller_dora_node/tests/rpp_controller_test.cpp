#include "nav2_rpp_port/rpp_controller.hpp"
#include <cassert>
#include <cmath>
int main() {
  using namespace nav2_rpp_port;
  RollingCostmap clear({2,2,0.05,0.17,0.04});
  RppController controller({});
  auto r = controller.compute({{0,0,0},{1,0,0}}, {}, clear);
  assert(r.valid && r.command.vx > 0 && r.command.vy == 0 && std::abs(r.command.wz)<1e-9);
  r = controller.compute({{0,0,0},{0.4,0.2,0}}, {}, clear);
  assert(r.valid && r.command.wz > 0 && r.command.vy == 0);
  auto right = controller.compute({{0,0,0},{0.4,-0.2,0}}, {}, clear);
  assert(right.valid && right.command.wz < 0);
  assert(r.command.vx < 0.04);
  auto near = controller.compute({{0,0,0},{0.1,0,0}}, {}, clear);
  assert(near.valid && near.command.vx < 0.04);
  RollingCostmap blocked({2,2,0.05,0.17,0.04});
  blocked.insertScanPoints({{0.24,0}});
  auto collision = controller.compute({{0,0,0},{1,0,0}}, {}, blocked);
  assert(!collision.valid && collision.reason == "collision_ahead");

  // A 60 x 37 cm rectangular chassis with a 3 cm margin extends 21.5 cm
  // forward, not 33 cm as the former circumscribed-circle model assumed.
  CostmapConfig rectangular_config{2,2,0.05,0.30,0.03};
  rectangular_config.footprint_half_length = 0.185;
  rectangular_config.footprint_half_width = 0.30;
  RollingCostmap rectangular(rectangular_config);
  rectangular.insertScanPoints({{0.25,0.0}});
  assert(rectangular.trajectoryCollisionFree(Trajectory{{0,0,0}}));

  rectangular.insertScanPoints({{0.0,0.32}});
  assert(!rectangular.trajectoryCollisionFree(Trajectory{{0,0,0}}));

  rectangular.insertScanPoints({{0.32,0.0}});
  assert(!rectangular.trajectoryCollisionFree(Trajectory{{0,0,1.5707963267948966}}));

  // Circular collision mode must take precedence over the retained physical
  // rectangle, which remains available to the laser self-filter.
  CostmapConfig circular_config{2,2,0.05,0.38,0.02};
  circular_config.footprint_half_length = 0.185;
  circular_config.footprint_half_width = 0.325;
  circular_config.use_circular_footprint = true;
  RollingCostmap circular(circular_config);
  circular.insertScanPoints({{0.39,0.0}});
  assert(!circular.trajectoryCollisionFree(Trajectory{{0,0,0}}));
}
