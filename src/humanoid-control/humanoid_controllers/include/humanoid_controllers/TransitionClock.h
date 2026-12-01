#pragma once

#include <cmath>

namespace humanoid_controller
{

// Count only observed control steps. A stopped controller must not complete a
// transition merely because observation/ROS time advanced while it was stopped.
class TransitionClock
{
public:
  static constexpr double kMaxStep = 0.02;  // 20 ms, above the normal 1-2 ms period.

  void reset(double time)
  {
    last_time_ = time;
    elapsed_ = 0.0;
    first_frame_ = true;
    discontinuity_ = false;
  }

  double advance(double time)
  {
    const double step = time - last_time_;
    discontinuity_ = !std::isfinite(time) || !std::isfinite(step) || step < 0.0 || step > kMaxStep;
    if (!std::isfinite(time))
      return elapsed_;
    last_time_ = time;
    if (!first_frame_ && !discontinuity_)
      elapsed_ += step;
    first_frame_ = false;
    return elapsed_;
  }

  bool discontinuity() const { return discontinuity_; }

private:
  double last_time_{0.0};
  double elapsed_{0.0};
  bool first_frame_{true};
  bool discontinuity_{false};
};

}  // namespace humanoid_controller
