#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <mutex>
#include <vector>
#include <wheel_arm_abs_vel/CalibrateRigidArmScale.h>
#include "wheel_arm_abs_vel/rigid_teleop/ros_geometry.h"

namespace rigid_teleop {
// Service waits on a background callback queue. Only a pending, stationary-session
// calibration consumes span samples. No worker waits for a frame or ROS service here.
class ArmScaleCalibration {
 public:
  ArmScaleCalibration(double nominal, double timeout, double initial)
      : nominal_(nominal), timeout_(timeout), scale_(initial) {
    if (!std::isfinite(nominal) || nominal <= 0) throw std::invalid_argument("invalid nominal_arm_span_m");
  }
  void observe(bool active, bool valid, bool interrupted, int64_t time, double span) {
    std::lock_guard<std::mutex> lock(mutex_);
    active_ = active;
    valid_count_ = valid ? (interrupted ? 1 : std::min(2,valid_count_+1)) : 0;
    last_ = time;
    if (!collecting_) return;
    if (active || !valid || interrupted) {
      abort_ = true;
    } else {
      samples_.push_back(span);
      if (first_ == 0) first_ = time;
    }
    cv_.notify_one();
  }
  double beginActive() {
    std::lock_guard<std::mutex> lock(mutex_);
    active_ = true;
    if (collecting_) {abort_ = true; cv_.notify_one();}
    return scale_;
  }
  using Service = wheel_arm_abs_vel::CalibrateRigidArmScale;
  bool request(Service::Request& req, Service::Response& out) {
    std::unique_lock<std::mutex> lock(mutex_);
    out.applied_scale = scale_;
    auto reject = [&](const char* why) {out.message = why; out.success = false; return true;};
    if (active_) return reject("Pause teleoperation before calibration");
    if (valid_count_ < 2 || (hostTimeNs()-last_)*1e-9 > timeout_)
      return reject("Three continuously valid devices required");
    if (req.reset_to_unity) {
      out.success = true; out.raw_scale = out.applied_scale = scale_ = 1.;
      out.message = "Unity scale selected for next arm anchor";
      return true;
    }
    const double duration = req.sample_duration_sec == 0 ? 2. : req.sample_duration_sec;
    if (!std::isfinite(duration) || duration <= 0) return reject("Duration must be finite and positive");
    collecting_ = true; abort_ = false; first_ = 0; samples_.clear();
    while (!abort_ && (first_ == 0 || (last_-first_)*1e-9 < duration)) {
      const auto last_sample = last_;
      if (!cv_.wait_for(lock,std::chrono::duration<double>(timeout_),[&]{return abort_ || last_ != last_sample;}))
        abort_ = true;
    }
    collecting_ = false;
    if (abort_ || active_ || samples_.size() < 3) return reject("Sampling interrupted or insufficient");
    // Select both middle order statistics for even sample counts.
    auto mid = samples_.begin()+samples_.size()/2;
    std::nth_element(samples_.begin(),mid,samples_.end());
    out.measured_span_m = samples_.size()%2 ? *mid : .5*(*mid + *std::max_element(samples_.begin(),mid));
    if (!(out.measured_span_m > 0)) return reject("Zero horizontal wrist span");
    out.raw_scale = nominal_/out.measured_span_m;
    out.applied_scale = scale_ = std::clamp(out.raw_scale,.85,1.20);
    out.success = true; out.message = "Scale selected for next arm anchor";
    return true;
  }
 private:
  const double nominal_,timeout_;
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  double scale_;
  int valid_count_=0;
  int64_t first_=0,last_=0;
  bool active_=false,collecting_=false,abort_=false;
  std::vector<double> samples_;
};
}  // namespace rigid_teleop
