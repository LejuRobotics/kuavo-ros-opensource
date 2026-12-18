#pragma once

#include "wheel_arm_abs_vel/VrRigidTeleopFrame.h"
#include "wheel_arm_abs_vel/rigid_teleop/ros_geometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>

namespace rigid_teleop {

// Protocol enum values synced from leju-robot-core QuestMotionFrame.idl
// (branch zhongxu/feat/quest-qrt1-protocol, QRT1 v1).
struct QuestDdsEnum {
  static constexpr uint8_t kSpaceUnknown = 0;
  static constexpr uint8_t kSpaceLocalFloor = 1;
  static constexpr uint8_t kSpaceStage = 2;

  static constexpr uint8_t kRouteNone = 0;
  static constexpr uint8_t kRouteView = 1;
  static constexpr uint8_t kRouteHand = 2;
  static constexpr uint8_t kRouteDetached = 3;

  static constexpr uint8_t kSelectionUnavailable = 0;
  static constexpr uint8_t kSelectionSelected = 1;

  static constexpr uint8_t kPoseTimeMonotonicNow = 2;
};

struct QuestDdsDeviceState {
  uint8_t source{0};
  uint8_t selection{0};
  bool active{false};
  int32_t locate_result{-1};
  uint64_t location_flags{0};
  uint64_t velocity_flags{0};
  bool pose_valid{false};
  bool velocity_valid{false};
  double px{0.}, py{0.}, pz{0.};
  double qx{0.}, qy{0.}, qz{0.}, qw{1.};
  double vx{0.}, vy{0.}, vz{0.};
  double wx{0.}, wy{0.}, wz{0.};
};

struct QuestDdsControllerInput {
  bool valid{false};
  float stick_x{0.f};
  float stick_y{0.f};
  float trigger{0.f};
  float grip{0.f};
  bool first_pressed{false};
  bool second_pressed{false};
  bool first_touched{false};
  bool second_touched{false};
  uint64_t sync_generation{0};
};

struct QuestDdsMotionSample {
  uint64_t sample_seq{0};
  uint64_t tx_seq{0};
  int64_t pose_time_ns{0};
  int64_t query_end_ns{0};
  int64_t send_time_ns{0};
  int64_t xr_time{0};
  uint64_t sync_generation{0};
  uint32_t tracking_epoch{0};
  uint8_t reference_space{0};
  QuestDdsDeviceState hmd{};
  QuestDdsDeviceState left_grip{};
  QuestDdsDeviceState right_grip{};
  QuestDdsControllerInput left_input{};
  QuestDdsControllerInput right_input{};
};

struct QuestDdsBridgeConfig {
  double nominal_rate_hz{120.0};
  int64_t max_source_age_ns{25'000'000LL};      // QRT1 default 25 ms (<=0 disables)
  int64_t stream_reset_gap_ns{350'000'000LL};   // Host gap indicating gateway stream restart
  int64_t input_invalid_hold_ns{500'000'000LL}; // Brief grace window before releasing grip on input loss
  uint64_t restart_seq_threshold{5};            // Low tx_seq/sample_seq indicating fresh stream
};

// Pure C++ adapter converting OpenXR QRT1 QuestMotionFrame_ samples into
// VrRigidTeleopFrame in robot axes (+X forward, +Y left, +Z up) with:
//   1. Independent per-device pose/velocity validation and OpenXR->robot conversion;
//   2. Monotonic frame_seq and safe tracking_epoch bumping across stream restarts
//      or reference-space/epoch changes (so downstream RigidMapper enters HOLD);
//   3. Fail-safe handling of ControllerInput.valid==false (e.g., DETACHED route or
//      transient dropout) so placeholder zeros never fabricate a button-release click
//      or suddenly drop a grasped object.
class QuestDdsBridgeAdapter {
 public:
  explicit QuestDdsBridgeAdapter(QuestDdsBridgeConfig cfg = {}) : cfg_(cfg) {}

  void reset() {
    initialized_ = false;
    has_emitted_ = false;
    last_receive_ns_ = 0;
    last_tx_seq_ = 0;
    last_sample_seq_ = 0;
    last_pose_time_ns_ = 0;
    last_sync_gen_ = 0;
    last_src_epoch_ = 0;
    last_ref_space_ = 0;
    out_frame_seq_ = 0;
    out_epoch_ = 0;
    accepted_count_ = 0;
    rejected_count_ = 0;
    stream_reset_count_ = 0;
    has_valid_input_.fill(false);
    last_valid_input_ns_.fill(0);
    last_valid_input_ = {};
  }

  // Called when the UDP session resets/reconnects or adopts a new QRT1 stream so the
  // next accepted MotionFrame starts a fresh ordering sequence without resetting the
  // downstream monotonic frame_seq or decreasing tracking_epoch.
  void markSessionReset() {
    if (initialized_) {
      initialized_ = false;
      ++stream_reset_count_;
    }
    last_tx_seq_ = 0;
    last_sample_seq_ = 0;
    last_pose_time_ns_ = 0;
    last_sync_gen_ = 0;
    last_src_epoch_ = 0;
    last_ref_space_ = 0;
    has_valid_input_.fill(false);
    last_valid_input_ns_.fill(0);
    last_valid_input_ = {};
  }

  bool convert(const QuestDdsMotionSample& sample, int64_t receive_time_ns,
               wheel_arm_abs_vel::VrRigidTeleopFrame& out,
               std::string* reject_reason = nullptr) {
    auto reject = [&](const char* reason) {
      ++rejected_count_;
      if (reject_reason) *reject_reason = reason;
      return false;
    };

    if (receive_time_ns <= 0) return reject("receive_time");
    if (has_emitted_ && receive_time_ns <= last_receive_ns_) {
      return reject("receive_order");
    }
    if (!std::isfinite(cfg_.nominal_rate_hz) || cfg_.nominal_rate_hz <= 0.) {
      return reject("nominal_rate");
    }
    if (sample.sample_seq == 0 || sample.tx_seq == 0 || sample.sync_generation == 0) {
      return reject("positive_sequence");
    }
    if (sample.reference_space != QuestDdsEnum::kSpaceLocalFloor &&
        sample.reference_space != QuestDdsEnum::kSpaceStage) {
      return reject("reference_space");
    }
    if (!(0 < sample.pose_time_ns && sample.pose_time_ns <= sample.query_end_ns &&
          sample.query_end_ns <= sample.send_time_ns)) {
      return reject("timestamps");
    }
    if (cfg_.max_source_age_ns > 0 &&
        (sample.send_time_ns - sample.pose_time_ns) > cfg_.max_source_age_ns) {
      return reject("source_age");
    }

    // Validate and convert all three devices before mutating adapter state.
    wheel_arm_abs_vel::VrRigidTeleopFrame candidate;
    candidate.header.frame_id = "vr_tracking_robot_axes";
    candidate.receive_time_ns = receive_time_ns;
    candidate.pose_time_ns = sample.pose_time_ns;
    candidate.send_time_ns = sample.send_time_ns;
    candidate.pose_time_domain = QuestDdsEnum::kPoseTimeMonotonicNow;
    candidate.nominal_rate_hz = static_cast<float>(cfg_.nominal_rate_hz);
    candidate.legacy_quest = false;

    const QuestDdsDeviceState* devices[3] = {
        &sample.left_grip, &sample.right_grip, &sample.hmd};
    for (int i = 0; i < 3; ++i) {
      const auto& dev = *devices[i];
      const bool is_hmd = (i == 2);
      candidate.pose_valid[i] = dev.pose_valid;
      candidate.twist_valid[i] = dev.velocity_valid;

      if (dev.pose_valid || dev.velocity_valid) {
        const bool valid_role = is_hmd
            ? (dev.source == QuestDdsEnum::kRouteView)
            : (dev.source == QuestDdsEnum::kRouteHand ||
               dev.source == QuestDdsEnum::kRouteDetached);
        if (!valid_role) return reject("device_source_role");
      }

      if (dev.pose_valid) {
        Sample s;
        s.p = openXrToRobot(dev.px, dev.py, dev.pz);
        s.q = Quat(dev.qw, -dev.qz, -dev.qx, dev.qy);
        const double qnorm = s.q.norm();
        if (!s.p.allFinite() || !std::isfinite(qnorm) ||
            std::abs(qnorm - 1.0) > 0.01) {
          return reject("invalid_pose");
        }
        s.q.normalize();
        candidate.pose[i] = writePose(s);
      } else {
        candidate.pose[i].orientation.w = 1.0;
      }

      if (dev.velocity_valid) {
        const Vec v = openXrToRobot(dev.vx, dev.vy, dev.vz);
        const Vec w = openXrToRobot(dev.wx, dev.wy, dev.wz);
        if (!v.allFinite() || !w.allFinite()) return reject("invalid_velocity");
        setXyz(candidate.twist[i].linear, v);
        setXyz(candidate.twist[i].angular, w);
      }
    }

    // Stream ordering vs. gateway stream-restart detection.
    bool is_new_stream = false;
    uint32_t next_epoch = out_epoch_;
    if (!initialized_) {
      if (has_emitted_ && out_epoch_ > 0) {
        next_epoch = out_epoch_ + 1u;
        is_new_stream = true;
      } else {
        next_epoch = sample.tracking_epoch > 0 ? sample.tracking_epoch : 1u;
      }
    } else {
      const bool long_gap =
          cfg_.stream_reset_gap_ns > 0 &&
          (receive_time_ns - last_receive_ns_) > cfg_.stream_reset_gap_ns;
      const bool seq_restarted =
          (sample.tx_seq <= last_tx_seq_ &&
           sample.tx_seq <= cfg_.restart_seq_threshold) ||
          (sample.sample_seq <= last_sample_seq_ &&
           sample.sample_seq <= cfg_.restart_seq_threshold);
      if (long_gap || seq_restarted) {
        is_new_stream = true;
        next_epoch = out_epoch_ + 1u;
      } else {
        if (sample.tx_seq <= last_tx_seq_ ||
            sample.sample_seq <= last_sample_seq_ ||
            sample.pose_time_ns <= last_pose_time_ns_ ||
            sample.sync_generation <= last_sync_gen_) {
          return reject("order");
        }
        if (sample.tracking_epoch < last_src_epoch_) {
          return reject("epoch_order");
        }
        if (sample.tracking_epoch > last_src_epoch_ ||
            sample.reference_space != last_ref_space_) {
          next_epoch = out_epoch_ + 1u;
        }
      }
    }

    // Validate sanitized controller inputs (invalid inputs never reject the frame).
    if (is_new_stream) {
      has_valid_input_.fill(false);
      last_valid_input_ns_.fill(0);
      last_valid_input_ = {};
      ++stream_reset_count_;
    }

    const QuestDdsControllerInput left_eff =
        resolveInput(0, sample.left_input, sample.sync_generation, receive_time_ns);
    const QuestDdsControllerInput right_eff =
        resolveInput(1, sample.right_input, sample.sync_generation, receive_time_ns);

    auto& b = candidate.buttons;
    b.left_x = left_eff.stick_x;
    b.left_y = left_eff.stick_y;
    b.left_trigger = left_eff.trigger;
    b.left_grip = left_eff.grip;
    b.left_first_button_pressed = left_eff.first_pressed;
    b.left_second_button_pressed = left_eff.second_pressed;
    b.left_first_button_touched = left_eff.first_touched;
    b.left_second_button_touched = left_eff.second_touched;

    b.right_x = right_eff.stick_x;
    b.right_y = right_eff.stick_y;
    b.right_trigger = right_eff.trigger;
    b.right_grip = right_eff.grip;
    b.right_first_button_pressed = right_eff.first_pressed;
    b.right_second_button_pressed = right_eff.second_pressed;
    b.right_first_button_touched = right_eff.first_touched;
    b.right_second_button_touched = right_eff.second_touched;

    // Commit state.
    initialized_ = true;
    has_emitted_ = true;
    last_receive_ns_ = receive_time_ns;
    last_tx_seq_ = sample.tx_seq;
    last_sample_seq_ = sample.sample_seq;
    last_pose_time_ns_ = sample.pose_time_ns;
    last_sync_gen_ = sample.sync_generation;
    last_src_epoch_ = sample.tracking_epoch;
    last_ref_space_ = sample.reference_space;
    out_epoch_ = next_epoch;
    candidate.frame_seq = ++out_frame_seq_;
    candidate.tracking_epoch = out_epoch_;
    ++accepted_count_;

    out = candidate;
    return true;
  }

  uint64_t acceptedCount() const { return accepted_count_; }
  uint64_t rejectedCount() const { return rejected_count_; }
  uint64_t streamResetCount() const { return stream_reset_count_; }
  uint32_t currentEpoch() const { return out_epoch_; }
  bool hasValidInput(int side) const { return side >= 0 && side < 2 && has_valid_input_[side]; }

 private:
  static Vec openXrToRobot(double x, double y, double z) {
    // OpenXR right-handed floor (+X right, +Y up, +Z back) ->
    // Robot right-handed (+X forward, +Y left, +Z up).
    return {-z, -x, y};
  }

  static bool isValidInput(const QuestDdsControllerInput& in, uint64_t frame_sync_gen) {
    if (!in.valid || in.sync_generation != frame_sync_gen) return false;
    if (!std::isfinite(in.stick_x) || !std::isfinite(in.stick_y) ||
        !std::isfinite(in.trigger) || !std::isfinite(in.grip)) {
      return false;
    }
    if (in.stick_x < -1.001f || in.stick_x > 1.001f ||
        in.stick_y < -1.001f || in.stick_y > 1.001f ||
        in.trigger < -0.001f || in.trigger > 1.001f ||
        in.grip < -0.001f || in.grip > 1.001f) {
      return false;
    }
    return true;
  }

  QuestDdsControllerInput resolveInput(int side, const QuestDdsControllerInput& in,
                                       uint64_t frame_sync_gen, int64_t now_ns) {
    if (isValidInput(in, frame_sync_gen)) {
      QuestDdsControllerInput clean = in;
      clean.stick_x = std::clamp(clean.stick_x, -1.0f, 1.0f);
      clean.stick_y = std::clamp(clean.stick_y, -1.0f, 1.0f);
      clean.trigger = std::clamp(clean.trigger, 0.0f, 1.0f);
      clean.grip = std::clamp(clean.grip, 0.0f, 1.0f);
      last_valid_input_[side] = clean;
      last_valid_input_ns_[side] = now_ns;
      has_valid_input_[side] = true;
      return clean;
    }

    if (!has_valid_input_[side]) {
      return QuestDdsControllerInput{};
    }

    // Per QRT1 spec §7.2 & §8: invalid input placeholders are NOT user releases.
    // Zero joystick axes immediately so base/lift never drift; keep grip/trigger/buttons
    // across brief glitches, and after input_invalid_hold_ns release grip cleanly so the
    // robot enters arm_release_hold while preserving trigger aperture.
    QuestDdsControllerInput held = last_valid_input_[side];
    held.valid = false;
    held.stick_x = 0.0f;
    held.stick_y = 0.0f;
    if (cfg_.input_invalid_hold_ns <= 0 ||
        (now_ns - last_valid_input_ns_[side]) > cfg_.input_invalid_hold_ns) {
      held.grip = 0.0f;
      held.first_pressed = false;
      held.second_pressed = false;
      held.first_touched = false;
      held.second_touched = false;
    }
    return held;
  }

  QuestDdsBridgeConfig cfg_;
  bool initialized_{false};
  bool has_emitted_{false};
  int64_t last_receive_ns_{0};
  uint64_t last_tx_seq_{0};
  uint64_t last_sample_seq_{0};
  int64_t last_pose_time_ns_{0};
  uint64_t last_sync_gen_{0};
  uint32_t last_src_epoch_{0};
  uint8_t last_ref_space_{0};
  uint64_t out_frame_seq_{0};
  uint32_t out_epoch_{0};
  uint64_t accepted_count_{0};
  uint64_t rejected_count_{0};
  uint64_t stream_reset_count_{0};
  std::array<bool, 2> has_valid_input_{{false, false}};
  std::array<int64_t, 2> last_valid_input_ns_{{0, 0}};
  std::array<QuestDdsControllerInput, 2> last_valid_input_{};
};

}  // namespace rigid_teleop
