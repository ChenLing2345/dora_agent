#include "timed_obstacle_memory.hpp"

#include <cassert>
#include <cmath>
#include <vector>

int main() {
  using obstacle_memory::Point2D;
  using obstacle_memory::Pose2D;
  using obstacle_memory::TimedObstacleMemory;

  TimedObstacleMemory memory(0.05, 10000);
  memory.observe({Point2D{1.0, 2.0}}, 1000);
  assert(memory.active(10999).size() == 1);
  assert(memory.active(11001).empty());

  memory.observe({Point2D{1.0, 2.0}}, 20000);
  memory.observe({Point2D{1.01, 2.01}}, 29000);
  assert(memory.active(35000).size() == 1);

  const Pose2D first_pose{0.0, 0.0, 0.0};
  const Point2D world = obstacle_memory::toWorld(Point2D{1.0, 0.0}, first_pose);
  const Pose2D moved_pose{0.5, 0.0, 0.0};
  const Point2D remembered_local = obstacle_memory::toLocal(world, moved_pose);
  assert(std::abs(remembered_local.x - 0.5) < 1e-9);
  assert(std::abs(remembered_local.y) < 1e-9);
}
