#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace velocity_ik {

// Bounded software phase-locked loop that aligns the IK SHM publish instant
// to land `target_lead_ns` before each hardware controller SHM read.
// Eliminates asynchronous 500 Hz beat collisions (2x jump / 0x freeze) caused
// by small clock-rate offsets between the IK timer and hardware controller loop
// while reducing average SHM read-wait latency. Fails safe (zero trim) whenever
// controller feedback is absent, stale, or disabled.
class ShmPhaseLock {
 public:
  struct Settings {
    bool enabled = true;
    int64_t target_lead_ns = 450000LL;        // publish 0.45 ms before next controller read
    int64_t max_feedback_age_ns = 20000000LL; // disable tracking if feedback > 20 ms old
    int64_t max_step_trim_ns = 80000LL;       // +/- 80 us (+/- 4% of 2 ms) per tick cap
    int64_t max_freq_trim_ns = 30000LL;       // +/- 30 us (+/- 1.5% = 15,000 ppm) rate trim cap
    double kp = 0.12;
    double ki = 0.002;                        // critically damped discrete PI (zeta ~ 0.99)
  };

  ShmPhaseLock() = default;
  explicit ShmPhaseLock(Settings s) : settings_(s) {}

  void configure(const Settings& s) {
    settings_ = s;
    reset();
  }

  void reset() {
    freq_trim_ns_ = 0.0;
    last_controller_ns_ = 0;
    last_publish_ns_ = 0;
    last_phase_error_ns_ = 0;
    locked_ = false;
  }

  // Returns signed adjustment (in ns) to add to nominal period_ns for next_due_ns.
  int64_t update(int64_t period_ns, int64_t publish_ns,
                 int64_t controller_ns, int64_t now_ns) {
    if (!settings_.enabled || period_ns <= 0 || publish_ns <= 0 || controller_ns <= 0) {
      decay();
      return 0;
    }
    const int64_t ctrl_age_ns = now_ns - controller_ns;
    const int64_t pub_age_ns = now_ns - publish_ns;
    if (ctrl_age_ns < -period_ns || ctrl_age_ns > settings_.max_feedback_age_ns ||
        pub_age_ns < -period_ns || pub_age_ns > settings_.max_feedback_age_ns) {
      decay();
      return 0;
    }
    if (controller_ns == last_controller_ns_ || publish_ns == last_publish_ns_) {
      // No new paired phase observation yet; keep gentle frequency hold without re-integrating.
      return clampTrim(static_cast<int64_t>(std::llround(freq_trim_ns_)), period_ns);
    }
    last_controller_ns_ = controller_ns;
    last_publish_ns_ = publish_ns;
    const int64_t lead = std::clamp<int64_t>(settings_.target_lead_ns, 0LL, period_ns / 2);
    const int64_t desired_offset = period_ns - lead;
    int64_t diff = (publish_ns - controller_ns) - desired_offset;
    diff %= period_ns;
    if (diff > period_ns / 2) diff -= period_ns;
    if (diff <= -period_ns / 2) diff += period_ns;

    last_phase_error_ns_ = diff;
    const double max_f = static_cast<double>(std::min<int64_t>(settings_.max_freq_trim_ns, period_ns / 20));
    freq_trim_ns_ = std::clamp(freq_trim_ns_ - settings_.ki * static_cast<double>(diff), -max_f, max_f);
    const int64_t raw_trim = static_cast<int64_t>(
        std::llround(freq_trim_ns_ - settings_.kp * static_cast<double>(diff)));
    locked_ = std::abs(diff) <= std::max<int64_t>(150000LL, lead / 2);
    return clampTrim(raw_trim, period_ns);
  }

  bool locked() const { return locked_; }
  double freqTrimNs() const { return freq_trim_ns_; }
  int64_t lastPhaseErrorNs() const { return last_phase_error_ns_; }

 private:
  void decay() {
    freq_trim_ns_ *= 0.95;
    if (std::abs(freq_trim_ns_) < 1.0) freq_trim_ns_ = 0.0;
    locked_ = false;
  }

  int64_t clampTrim(int64_t trim, int64_t period_ns) const {
    const int64_t cap = std::min<int64_t>(settings_.max_step_trim_ns, period_ns / 10);
    return std::clamp<int64_t>(trim, -cap, cap);
  }

  Settings settings_{};
  double freq_trim_ns_{0.0};
  int64_t last_controller_ns_{0};
  int64_t last_publish_ns_{0};
  int64_t last_phase_error_ns_{0};
  bool locked_{false};
};

} // namespace velocity_ik
