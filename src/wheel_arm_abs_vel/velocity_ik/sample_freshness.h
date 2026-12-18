#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace velocity_ik {
// ROS stamps are compared only with the same ROS clock. Expiry after receipt
// uses steady time, so a wall-clock adjustment cannot extend a sample lease.
inline double transportAge(int64_t published_ns, int64_t received_ns) {
  if (published_ns <= 0 || received_ns < published_ns)
    return std::numeric_limits<double>::infinity();
  return static_cast<double>(received_ns - published_ns) * 1e-9;
}

class MeasurementFreshness {
 public:
  bool observe(int64_t source_ns, int64_t ros_now_ns, int64_t steady_now_ns,
               double timeout_s) {
    const double transport_age = transportAge(source_ns, ros_now_ns);
    if (!std::isfinite(timeout_s) || timeout_s <= 0 ||
        !std::isfinite(transport_age) || transport_age > timeout_s ||
        source_ns <= last_source_ns_ || steady_now_ns <= 0 ||
        (received_ns_ && steady_now_ns < received_ns_)) return false;
    last_source_ns_ = source_ns;
    received_ns_ = steady_now_ns;
    source_age_s_ = transport_age;
    return true;
  }
  // Freshness check for cross-host ROS topics (e.g. chassis /odom published on
  // an unsynchronized peer PC). When the sender and receiver ROS clocks agree,
  // delegates to observe(). When an inter-host wall-clock offset exists, proves
  // live 1:1 streaming across consecutive stamps before locking the
  // sender-to-steady offset, tracks realistic NTP/chrony slew, rejects
  // duplicates, out-of-order stamps, queued delays > timeout_s, and steady
  // expiry, and automatically re-locks if the peer clock slews or steps past
  // timeout_s while remaining a verified live 1:1 stream.
  bool observeAllowClockOffset(int64_t source_ns, int64_t ros_now_ns,
                               int64_t steady_now_ns, double timeout_s) {
    if (!std::isfinite(timeout_s) || timeout_s <= 0 || source_ns <= 0 ||
        steady_now_ns <= 0)
      return false;
    if (!remote_offset_locked_) {
      const double same_clock_age = transportAge(source_ns, ros_now_ns);
      if (std::isfinite(same_clock_age) && same_clock_age <= timeout_s) {
        return observe(source_ns, ros_now_ns, steady_now_ns, timeout_s);
      }
      if (probe_source_ns_ > 0 && probe_steady_ns_ > 0) {
        const double dt_src =
            static_cast<double>(source_ns - probe_source_ns_) * 1e-9;
        const double dt_steady =
            static_cast<double>(steady_now_ns - probe_steady_ns_) * 1e-9;
        if (dt_src > 0.0 && dt_steady > 0.0 && dt_src <= timeout_s &&
            dt_steady <= timeout_s &&
            std::abs(dt_src - dt_steady) <= 0.5 * timeout_s) {
          const int64_t offset_prev = probe_steady_ns_ - probe_source_ns_;
          const int64_t offset_curr = steady_now_ns - source_ns;
          remote_min_offset_ns_ = std::min(offset_prev, offset_curr);
          remote_offset_locked_ = true;
          ++remote_offset_lock_count_;
          clearRelockProbe();
          last_source_ns_ = source_ns;
          received_ns_ = steady_now_ns;
          source_age_s_ = std::max(
              0.0, static_cast<double>(offset_curr - remote_min_offset_ns_) * 1e-9);
          return true;
        }
      }
      probe_source_ns_ = source_ns;
      probe_steady_ns_ = steady_now_ns;
      return false;
    }
    if (steady_now_ns < received_ns_) return false;
    if (source_ns == last_source_ns_) {
      clearRelockProbe();
      return false;
    }
    const int64_t offset_ns = steady_now_ns - source_ns;
    if (source_ns < last_source_ns_) {
      return observeRelockCandidate(source_ns, steady_now_ns, offset_ns, timeout_s);
    }
    int64_t baseline_ns = remote_min_offset_ns_;
    if (offset_ns < baseline_ns) {
      const double lead_s = static_cast<double>(baseline_ns - offset_ns) * 1e-9;
      if (lead_s > 0.5 * timeout_s) {
        remote_offset_locked_ = false;
        clearRelockProbe();
        probe_source_ns_ = source_ns;
        probe_steady_ns_ = steady_now_ns;
        return false;
      }
      baseline_ns = offset_ns;
    } else {
      // Allow up to 10% gradual cross-host clock slew (e.g. chrony/NTP slewing
      // or peer EKF clock drift on UCore), bounded to at most 10% of timeout_s
      // per accepted step so stale/queued samples after long gaps stay rejected.
      const int64_t timeout_ns = static_cast<int64_t>(timeout_s * 1e9);
      const int64_t dt_steady_ns =
          std::min(steady_now_ns - received_ns_, timeout_ns);
      const int64_t max_drift_ns =
          static_cast<int64_t>(static_cast<double>(dt_steady_ns) * 1.0e-1);
      baseline_ns += std::min(offset_ns - baseline_ns, max_drift_ns);
    }
    const double excess_age =
        static_cast<double>(offset_ns - baseline_ns) * 1e-9;
    if (!std::isfinite(excess_age) || excess_age > timeout_s) {
      return observeRelockCandidate(source_ns, steady_now_ns, offset_ns, timeout_s);
    }
    clearRelockProbe();
    remote_min_offset_ns_ = baseline_ns;
    last_source_ns_ = source_ns;
    received_ns_ = steady_now_ns;
    source_age_s_ = std::max(0.0, excess_age);
    return true;
  }
  bool remoteClockOffsetActive() const { return remote_offset_locked_; }
  uint64_t remoteClockOffsetLockCount() const { return remote_offset_lock_count_; }
  double age(int64_t steady_now_ns) const {
    if (!received_ns_ || steady_now_ns < received_ns_)
      return std::numeric_limits<double>::infinity();
    return source_age_s_ + static_cast<double>(steady_now_ns - received_ns_) * 1e-9;
  }
 private:
  void clearRelockProbe() {
    relock_start_source_ns_ = 0;
    relock_start_steady_ns_ = 0;
    relock_probe_source_ns_ = 0;
    relock_probe_steady_ns_ = 0;
    relock_min_offset_ns_ = 0;
    relock_live_streak_ = 0;
  }
  bool observeRelockCandidate(int64_t source_ns, int64_t steady_now_ns,
                              int64_t offset_ns, double timeout_s) {
    if (relock_probe_source_ns_ > 0 && relock_probe_steady_ns_ > 0) {
      const double dt_src =
          static_cast<double>(source_ns - relock_probe_source_ns_) * 1e-9;
      const double dt_steady =
          static_cast<double>(steady_now_ns - relock_probe_steady_ns_) * 1e-9;
      const double tol_s = std::min(0.25 * timeout_s, 0.05);
      const bool pair_live =
          dt_src > 0.0 && dt_steady > 0.0 &&
          dt_src <= timeout_s && dt_steady <= timeout_s &&
          std::abs(dt_src - dt_steady) <= tol_s;
      if (pair_live) {
        ++relock_live_streak_;
        relock_probe_source_ns_ = source_ns;
        relock_probe_steady_ns_ = steady_now_ns;
        relock_min_offset_ns_ = std::min(relock_min_offset_ns_, offset_ns);
        const double span_src =
            static_cast<double>(source_ns - relock_start_source_ns_) * 1e-9;
        const double span_steady =
            static_cast<double>(steady_now_ns - relock_start_steady_ns_) * 1e-9;
        const double min_span_s = std::min(0.02, 0.25 * timeout_s);
        if (relock_live_streak_ >= 3 && span_steady >= min_span_s &&
            span_src >= 0.5 * span_steady && span_src <= 1.5 * span_steady &&
            std::abs(span_src - span_steady) <= tol_s) {
          remote_min_offset_ns_ = relock_min_offset_ns_;
          ++remote_offset_lock_count_;
          last_source_ns_ = source_ns;
          received_ns_ = steady_now_ns;
          source_age_s_ = std::max(
              0.0, static_cast<double>(offset_ns - remote_min_offset_ns_) * 1e-9);
          clearRelockProbe();
          return true;
        }
        return false;
      }
    }
    relock_start_source_ns_ = source_ns;
    relock_start_steady_ns_ = steady_now_ns;
    relock_probe_source_ns_ = source_ns;
    relock_probe_steady_ns_ = steady_now_ns;
    relock_min_offset_ns_ = offset_ns;
    relock_live_streak_ = 1;
    return false;
  }
  int64_t last_source_ns_{0}, received_ns_{0};
  double source_age_s_{0};
  bool remote_offset_locked_{false};
  uint64_t remote_offset_lock_count_{0};
  int64_t probe_source_ns_{0}, probe_steady_ns_{0}, remote_min_offset_ns_{0};
  int64_t relock_start_source_ns_{0}, relock_start_steady_ns_{0};
  int64_t relock_probe_source_ns_{0}, relock_probe_steady_ns_{0};
  int64_t relock_min_offset_ns_{0};
  int relock_live_streak_{0};
};
}  // namespace velocity_ik
