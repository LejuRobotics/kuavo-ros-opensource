#pragma once

#include "wheel_arm_abs_vel/rigid_teleop/mapper.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace rigid_teleop {

// Single-frame & FOV-reentry optical tracking discontinuity guard for VR controller / HMD poses.
//
// Design contract:
//   1. Zero-latency bit-exact pass-through: normal and fast human motion (up to
//      max_linear_speed_m_s * dt + position_slack_m and max_angular_speed_rad_s * dt +
//      orientation_slack_rad) passes through bit-for-bit unmodified with zero lag.
//   2. Quarantine transient glitches & pure-translation optical teleports: when a single-frame
//      step exceeds physical human limits (e.g. chest-mounted Quest 3 100-250 mm FOV-return SLAM
//      relocalisation with ~0 deg IMU rotation), holds the pre-jump pose with zero twist.
//      - If raw snaps back within tolerance, tracking resumes immediately (0.0 mm twitch).
//      - Pure-translation teleports wait up to teleport_hold_s (default 0.10 s) for snap-back.
//   3. C1 acceleration-bounded S-curve rejoin (never deadlocks, zero velocity step):
//      if a shifted plateau persists beyond confirm_frames & teleport_hold_s, ramps velocity from
//      0 smoothly under rejoin_linear_accel_m_s2 / rejoin_angular_accel_rad_s2 and decelerates
//      parabolically into exact bit-for-bit convergence with raw.
//   4. Non-latching gap recovery: stream gaps > max_gap_s reset baseline cleanly.
struct PoseJumpGuardConfig {
  bool enabled = true;
  double max_linear_speed_m_s = 6.0;
  double position_slack_m = 0.020;
  double max_angular_speed_rad_s = 50.0;
  double orientation_slack_rad = 0.15;
  double max_gap_s = 0.25;
  int confirm_frames = 3;
  double pure_translation_max_ori_rad = 0.08726646259971647;  // 5.0 deg
  double teleport_hold_s = 0.10;
  double rejoin_linear_speed_m_s = 0.65;
  double rejoin_angular_speed_rad_s = 3.0;
  double rejoin_linear_accel_m_s2 = 4.5;
  double rejoin_angular_accel_rad_s2 = 22.0;
  double snap_back_pos_tol_m = 0.050;
  double snap_back_ori_tol_rad = 0.25;

  void validate() const {
    auto finitePositive = [](double v, const char* name) {
      if (!(std::isfinite(v) && v > 0.0))
        throw std::invalid_argument(std::string("PoseJumpGuardConfig: ") + name + " must be finite and positive");
    };
    auto finiteNonNeg = [](double v, const char* name) {
      if (!(std::isfinite(v) && v >= 0.0))
        throw std::invalid_argument(std::string("PoseJumpGuardConfig: ") + name + " must be finite and non-negative");
    };
    finitePositive(max_linear_speed_m_s, "max_linear_speed_m_s");
    finiteNonNeg(position_slack_m, "position_slack_m");
    finitePositive(max_angular_speed_rad_s, "max_angular_speed_rad_s");
    finiteNonNeg(orientation_slack_rad, "orientation_slack_rad");
    finitePositive(max_gap_s, "max_gap_s");
    if (confirm_frames < 1)
      throw std::invalid_argument("PoseJumpGuardConfig: confirm_frames must be >= 1");
    finiteNonNeg(pure_translation_max_ori_rad, "pure_translation_max_ori_rad");
    finiteNonNeg(teleport_hold_s, "teleport_hold_s");
    finitePositive(rejoin_linear_speed_m_s, "rejoin_linear_speed_m_s");
    finitePositive(rejoin_angular_speed_rad_s, "rejoin_angular_speed_rad_s");
    finitePositive(rejoin_linear_accel_m_s2, "rejoin_linear_accel_m_s2");
    finitePositive(rejoin_angular_accel_rad_s2, "rejoin_angular_accel_rad_s2");
    finiteNonNeg(snap_back_pos_tol_m, "snap_back_pos_tol_m");
    finiteNonNeg(snap_back_ori_tol_rad, "snap_back_ori_tol_rad");
  }
};

enum class PoseJumpStatus {
  kPassThrough = 0,
  kReset = 1,
  kQuarantined = 2,
  kRecovering = 3,
};

struct PoseJumpResult {
  Sample sample;
  PoseJumpStatus status = PoseJumpStatus::kPassThrough;
  double raw_pos_step_m = 0.0;
  double raw_ori_step_rad = 0.0;
  double pos_limit_m = 0.0;
  double ori_limit_rad = 0.0;
  bool twist_zeroed = false;
};

class PoseJumpGuard {
 public:
  explicit PoseJumpGuard(const PoseJumpGuardConfig& cfg = {}) : cfg_(cfg) {
    cfg_.validate();
  }

  void setConfig(const PoseJumpGuardConfig& cfg) {
    cfg.validate();
    cfg_ = cfg;
    reset();
  }

  const PoseJumpGuardConfig& config() const { return cfg_; }

  void reset() {
    initialized_ = false;
    state_ = State::kTracking;
    last_time_s_ = 0.0;
    quarantine_start_s_ = 0.0;
    candidate_stable_frames_ = 0;
    pure_translation_teleport_ = false;
    trigger_pos_step_m_ = 0.0;
    trigger_ori_step_rad_ = 0.0;
    rejoin_v_.setZero();
    rejoin_w_.setZero();
  }

  PoseJumpStatus status() const {
    if (!initialized_) return PoseJumpStatus::kPassThrough;
    switch (state_) {
      case State::kTracking: return PoseJumpStatus::kPassThrough;
      case State::kQuarantined: return PoseJumpStatus::kQuarantined;
      case State::kRecovering: return PoseJumpStatus::kRecovering;
    }
    return PoseJumpStatus::kPassThrough;
  }

  bool active() const {
    return initialized_ && state_ != State::kTracking;
  }

  uint64_t jumpCount() const { return jump_count_; }

  PoseJumpResult filter(const Sample& raw, bool twist_valid, double time_s) {
    PoseJumpResult res;
    res.sample = raw;
    if (!cfg_.enabled) {
      return res;
    }
    if (!std::isfinite(time_s) || !raw.p.allFinite() || !raw.q.coeffs().allFinite()) {
      reset();
      res.status = PoseJumpStatus::kReset;
      return res;
    }
    if (!initialized_) {
      return acceptReset(raw, twist_valid, time_s);
    }

    const double dt = time_s - last_time_s_;
    if (dt < 0.0 || dt > cfg_.max_gap_s) {
      return acceptReset(raw, twist_valid, time_s);
    }
    if (dt == 0.0) {
      res.sample = last_out_;
      if (state_ != State::kTracking) {
        res.sample.v.setZero();
        res.sample.w.setZero();
        res.twist_zeroed = true;
      }
      res.status = status();
      return res;
    }

    const double pos_limit = cfg_.position_slack_m + cfg_.max_linear_speed_m_s * dt;
    const double ori_limit = cfg_.orientation_slack_rad + cfg_.max_angular_speed_rad_s * dt;
    res.pos_limit_m = pos_limit;
    res.ori_limit_rad = ori_limit;

    if (state_ == State::kTracking) {
      const double dp = (raw.p - last_out_.p).norm();
      const double dth = quatAngle(last_out_.q, raw.q);
      res.raw_pos_step_m = dp;
      res.raw_ori_step_rad = dth;
      if (dp <= pos_limit && dth <= ori_limit) {
        last_out_ = raw;
        last_raw_ = raw;
        last_time_s_ = time_s;
        rejoin_v_ = twist_valid ? raw.v : Vec::Zero();
        rejoin_w_ = twist_valid ? raw.w : Vec::Zero();
        res.sample = raw;
        res.status = PoseJumpStatus::kPassThrough;
        return res;
      }
      // Single-frame optical discontinuity detected: quarantine at pre-jump pose with zero twist.
      ++jump_count_;
      state_ = State::kQuarantined;
      quarantine_start_s_ = time_s;
      candidate_ = raw;
      candidate_stable_frames_ = 1;
      pure_translation_teleport_ =
          (dp > pos_limit) && (dth <= cfg_.pure_translation_max_ori_rad);
      trigger_pos_step_m_ = (dp > pos_limit) ? dp : 0.0;
      trigger_ori_step_rad_ = (dth > ori_limit) ? dth : 0.0;
      rejoin_v_.setZero();
      rejoin_w_.setZero();
      last_raw_ = raw;
      last_time_s_ = time_s;
      res.sample = makeHeldSample();
      res.status = PoseJumpStatus::kQuarantined;
      res.twist_zeroed = true;
      return res;
    }

    if (state_ == State::kQuarantined) {
      const double dp_held = (raw.p - last_out_.p).norm();
      const double dth_held = quatAngle(last_out_.q, raw.q);
      res.raw_pos_step_m = dp_held;
      res.raw_ori_step_rad = dth_held;
      // dt-independent snap-back tolerances prevent a dropped packet from admitting the glitch plateau.
      const double snap_p_tol = trigger_pos_step_m_ > 0.0
          ? std::min(cfg_.snap_back_pos_tol_m, 0.5 * trigger_pos_step_m_)
          : cfg_.snap_back_pos_tol_m;
      const double snap_o_tol = trigger_ori_step_rad_ > 0.0
          ? std::min(cfg_.snap_back_ori_tol_rad, 0.5 * trigger_ori_step_rad_)
          : cfg_.snap_back_ori_tol_rad;
      if (dp_held <= snap_p_tol && dth_held <= snap_o_tol) {
        state_ = State::kTracking;
        candidate_stable_frames_ = 0;
        pure_translation_teleport_ = false;
        last_out_ = raw;
        last_raw_ = raw;
        last_time_s_ = time_s;
        rejoin_v_ = twist_valid ? raw.v : Vec::Zero();
        rejoin_w_ = twist_valid ? raw.w : Vec::Zero();
        res.sample = raw;
        res.status = PoseJumpStatus::kPassThrough;
        return res;
      }

      const double dp_cand = (raw.p - candidate_.p).norm();
      const double dth_cand = quatAngle(candidate_.q, raw.q);
      if (dp_cand <= pos_limit && dth_cand <= ori_limit) {
        candidate_ = raw;
        ++candidate_stable_frames_;
      } else {
        candidate_ = raw;
        candidate_stable_frames_ = 1;
        quarantine_start_s_ = time_s;
        pure_translation_teleport_ =
            (dp_held > pos_limit) && (dth_held <= cfg_.pure_translation_max_ori_rad);
      }

      const double elapsed = time_s - quarantine_start_s_;
      const double required_hold_s =
          pure_translation_teleport_ ? cfg_.teleport_hold_s : 0.0;
      if (candidate_stable_frames_ >= cfg_.confirm_frames &&
          elapsed >= required_hold_s) {
        state_ = State::kRecovering;
        rejoin_v_.setZero();
        rejoin_w_.setZero();
        return stepRecovery(raw, twist_valid, dt, time_s, pos_limit, ori_limit);
      }

      last_raw_ = raw;
      last_time_s_ = time_s;
      res.sample = makeHeldSample();
      res.status = PoseJumpStatus::kQuarantined;
      res.twist_zeroed = true;
      return res;
    }

    // State::kRecovering
    const double dp_raw = (raw.p - last_raw_.p).norm();
    const double dth_raw = quatAngle(last_raw_.q, raw.q);
    if (dp_raw > pos_limit || dth_raw > ori_limit) {
      const double dp_out = (raw.p - last_out_.p).norm();
      const double dth_out = quatAngle(last_out_.q, raw.q);
      if (dp_out <= cfg_.snap_back_pos_tol_m && dth_out <= cfg_.snap_back_ori_tol_rad) {
        state_ = State::kTracking;
        last_out_ = raw;
        last_raw_ = raw;
        last_time_s_ = time_s;
        rejoin_v_ = twist_valid ? raw.v : Vec::Zero();
        rejoin_w_ = twist_valid ? raw.w : Vec::Zero();
        res.sample = raw;
        res.raw_pos_step_m = dp_out;
        res.raw_ori_step_rad = dth_out;
        res.status = PoseJumpStatus::kPassThrough;
        return res;
      }
      // Secondary jump during recovery: re-quarantine cleanly from current blended output.
      ++jump_count_;
      state_ = State::kQuarantined;
      quarantine_start_s_ = time_s;
      candidate_ = raw;
      candidate_stable_frames_ = 1;
      pure_translation_teleport_ =
          (dp_raw > pos_limit) && (dth_raw <= cfg_.pure_translation_max_ori_rad);
      trigger_pos_step_m_ = (dp_raw > pos_limit) ? dp_raw : 0.0;
      trigger_ori_step_rad_ = (dth_raw > ori_limit) ? dth_raw : 0.0;
      rejoin_v_.setZero();
      rejoin_w_.setZero();
      last_raw_ = raw;
      last_time_s_ = time_s;
      res.sample = makeHeldSample();
      res.raw_pos_step_m = dp_raw;
      res.raw_ori_step_rad = dth_raw;
      res.status = PoseJumpStatus::kQuarantined;
      res.twist_zeroed = true;
      return res;
    }

    return stepRecovery(raw, twist_valid, dt, time_s, pos_limit, ori_limit);
  }

 private:
  enum class State {
    kTracking,
    kQuarantined,
    kRecovering,
  };

  static double quatAngle(const Quat& a, const Quat& b) {
    const double d = std::min(1.0, std::abs(a.normalized().dot(b.normalized())));
    return 2.0 * std::acos(d);
  }

  static Vec logSO3(const Quat& q_in) {
    Quat q = q_in.normalized();
    if (q.w() < 0.0) q.coeffs() = -q.coeffs();
    const double sin_half = q.vec().norm();
    if (sin_half < 1e-12) return Vec::Zero();
    const double angle = 2.0 * std::atan2(sin_half, q.w());
    return (angle / sin_half) * q.vec();
  }

  static Quat expSO3(const Vec& r) {
    const double theta = r.norm();
    if (theta < 1e-12) {
      return Quat(1.0, 0.5 * r.x(), 0.5 * r.y(), 0.5 * r.z()).normalized();
    }
    return Quat(Eigen::AngleAxisd(theta, r / theta)).normalized();
  }

  Sample makeHeldSample() const {
    Sample held = last_out_;
    held.v.setZero();
    held.w.setZero();
    return held;
  }

  PoseJumpResult acceptReset(const Sample& raw, bool twist_valid, double time_s) {
    initialized_ = true;
    state_ = State::kTracking;
    last_out_ = raw;
    last_raw_ = raw;
    last_time_s_ = time_s;
    quarantine_start_s_ = 0.0;
    candidate_stable_frames_ = 0;
    pure_translation_teleport_ = false;
    trigger_pos_step_m_ = 0.0;
    trigger_ori_step_rad_ = 0.0;
    rejoin_v_ = twist_valid ? raw.v : Vec::Zero();
    rejoin_w_ = twist_valid ? raw.w : Vec::Zero();
    PoseJumpResult res;
    res.sample = raw;
    res.status = PoseJumpStatus::kReset;
    return res;
  }

  PoseJumpResult stepRecovery(const Sample& raw, bool twist_valid, double dt, double time_s,
                              double pos_limit, double ori_limit) {
    PoseJumpResult res;
    res.pos_limit_m = pos_limit;
    res.ori_limit_rad = ori_limit;

    const Vec dp = raw.p - last_out_.p;
    const double dist = dp.norm();
    const Quat q_prev = last_out_.q.normalized();
    Quat q_tgt = raw.q.normalized();
    if (q_prev.dot(q_tgt) < 0.0) q_tgt.coeffs() = -q_tgt.coeffs();
    const Vec rot_err = logSO3(q_tgt * q_prev.inverse());
    const double ang = rot_err.norm();
    res.raw_pos_step_m = dist;
    res.raw_ori_step_rad = ang;

    Vec v_ff = twist_valid ? raw.v : Vec::Zero();
    const double v_ff_norm = v_ff.norm();
    if (v_ff_norm > cfg_.rejoin_linear_speed_m_s) {
      v_ff *= (cfg_.rejoin_linear_speed_m_s / v_ff_norm);
    }
    Vec w_ff = twist_valid ? raw.w : Vec::Zero();
    const double w_ff_norm = w_ff.norm();
    if (w_ff_norm > cfg_.rejoin_angular_speed_rad_s) {
      w_ff *= (cfg_.rejoin_angular_speed_rad_s / w_ff_norm);
    }

    const double a_max = cfg_.rejoin_linear_accel_m_s2;
    const double alpha_max = cfg_.rejoin_angular_accel_rad_s2;
    const double max_dv = a_max * dt;
    const double max_dw = alpha_max * dt;

    const double v_close = std::min({
        cfg_.rejoin_linear_speed_m_s,
        std::sqrt(2.0 * 0.85 * a_max * dist),
        14.0 * dist});
    const Vec dir_p = (dist > 1.0e-12) ? Vec(dp / dist) : Vec(Vec::Zero());
    const Vec v_des = v_ff + v_close * dir_p;
    const Vec dv = v_des - rejoin_v_;
    const Vec v_next = (dv.norm() <= max_dv) ? v_des : Vec(rejoin_v_ + (max_dv / dv.norm()) * dv);

    const double w_close = std::min({
        cfg_.rejoin_angular_speed_rad_s,
        std::sqrt(2.0 * 0.85 * alpha_max * ang),
        14.0 * ang});
    const Vec dir_q = (ang > 1.0e-12) ? Vec(rot_err / ang) : Vec(Vec::Zero());
    const Vec w_des = w_ff + w_close * dir_q;
    const Vec dw = w_des - rejoin_w_;
    const Vec w_next = (dw.norm() <= max_dw) ? w_des : Vec(rejoin_w_ + (max_dw / dw.norm()) * dw);

    const bool pos_converged =
        (dist <= 5.0e-4) && ((v_next - v_ff).norm() <= max_dv + 1.0e-3);
    const bool ori_converged =
        (ang <= 2.5e-3) && ((w_next - w_ff).norm() <= max_dw + 5.0e-3);

    if (pos_converged && ori_converged) {
      state_ = State::kTracking;
      last_out_ = raw;
      last_raw_ = raw;
      last_time_s_ = time_s;
      rejoin_v_ = twist_valid ? raw.v : Vec::Zero();
      rejoin_w_ = twist_valid ? raw.w : Vec::Zero();
      res.sample = raw;
      res.status = PoseJumpStatus::kPassThrough;
      return res;
    }

    Vec step_p = v_next * dt;
    if (dist > 1.0e-9) {
      const double along_p = step_p.dot(dir_p);
      if (along_p > dist) {
        step_p -= (along_p - dist) * dir_p;
      }
    }
    Vec step_q = w_next * dt;
    if (ang > 1.0e-9) {
      const double along_q = step_q.dot(dir_q);
      if (along_q > ang) {
        step_q -= (along_q - ang) * dir_q;
      }
    }

    Sample out;
    out.p = last_out_.p + step_p;
    out.q = (expSO3(step_q) * q_prev).normalized();
    out.v = step_p / dt;
    out.w = step_q / dt;

    rejoin_v_ = out.v;
    rejoin_w_ = out.w;
    last_out_ = out;
    last_raw_ = raw;
    last_time_s_ = time_s;
    res.sample = out;
    res.status = PoseJumpStatus::kRecovering;
    return res;
  }

  PoseJumpGuardConfig cfg_;
  bool initialized_ = false;
  State state_ = State::kTracking;
  double last_time_s_ = 0.0;
  double quarantine_start_s_ = 0.0;
  int candidate_stable_frames_ = 0;
  bool pure_translation_teleport_ = false;
  double trigger_pos_step_m_ = 0.0;
  double trigger_ori_step_rad_ = 0.0;
  uint64_t jump_count_ = 0;
  Vec rejoin_v_ = Vec::Zero();
  Vec rejoin_w_ = Vec::Zero();
  Sample last_out_;
  Sample last_raw_;
  Sample candidate_;
};

}  // namespace rigid_teleop
