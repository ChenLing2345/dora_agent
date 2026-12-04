#include "terminal_goal_progress.hpp"

#include <cstdlib>
#include <iostream>

void Require(bool condition, const char *message)
{
  if (!condition)
  {
    std::cerr << message << std::endl;
    std::exit(1);
  }
}

int main()
{
  TerminalGoalProgress progress({0.01, 0.05, 15000});
  Require(!progress.stalled(0.035, 1.85, 1000), "initial pose must start a window");
  // A slowly rotating robot is making useful progress even when its XY pose is fixed.
  Require(!progress.stalled(0.035, 1.79, 14000), "yaw improvement must extend the window");
  Require(!progress.stalled(0.035, 1.74, 27000), "continued alignment must remain active");
  // Oscillation and localization noise must not count as goal progress.
  Require(!progress.stalled(0.047, 1.80, 41000), "a short pause must remain allowed");
  Require(progress.stalled(0.032, 1.76, 42001), "oscillation must stop after timeout");
  progress.clear();
  Require(!progress.stalled(0.13, 0.02, 50000), "leaving and reentering near goal resets window");
  Require(!progress.stalled(0.115, 0.02, 64000), "translation toward goal must extend window");
  Require(progress.stalled(0.115, 0.02, 79001), "stalled translation must stop");
}
