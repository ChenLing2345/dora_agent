#include "supervisor_cancel.hpp"

#include <cassert>
#include <iostream>

int main() {
  SupervisorCancelLatch latch;
  assert(latch.observeGoal("point1-old"));
  assert(!latch.cancelled());

  latch.cancel("cancel-1");
  assert(latch.cancelled());
  assert(latch.cancelId() == "cancel-1");
  assert(!latch.observeGoal("point1-old"));
  assert(latch.cancelled());
  assert(!latch.observeGoal(""));
  assert(latch.cancelled());

  assert(latch.observeGoal("point1-new"));
  assert(!latch.cancelled());
  assert(latch.goalId() == "point1-new");
  assert(latch.cancelId().empty());

  latch.cancel("cancel-2");
  latch.cancel("cancel-3");
  assert(latch.cancelled());
  assert(latch.cancelId() == "cancel-3");

  std::cout << "supervisor cancel latch: PASS\n";
  return 0;
}
