#pragma once

#include <cstdint>

struct ContinuityPose2D
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};
};

struct PoseContinuityConfig
{
  double max_linear_delta{0.35};
  double max_angular_delta{0.70};
  int64_t window_ms{1500};
};

struct PoseContinuityResult
{
  bool accepted{false};
  bool jump_detected{false};
  double linear_delta{0.0};
  double angular_delta{0.0};
};

class PoseContinuityGuard
{
public:
  explicit PoseContinuityGuard(PoseContinuityConfig config);
  PoseContinuityResult update(const ContinuityPose2D &pose, int64_t stamp_ms);

private:
  PoseContinuityConfig config_;
  ContinuityPose2D last_pose_;
  int64_t last_stamp_ms_{0};
  bool have_pose_{false};
};
