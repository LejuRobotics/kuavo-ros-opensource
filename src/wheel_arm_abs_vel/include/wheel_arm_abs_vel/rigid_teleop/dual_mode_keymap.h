#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace rigid_teleop {

enum class OperationMode : uint8_t {
  kWork = 0,
  kMove = 1,
};

enum class TeleopMode : uint8_t {
  kAbsolute = 0,
  kIncremental = 1,
};

enum class HapticHand : uint8_t {
  kLeft = 1,
  kRight = 2,
  kBoth = 3,
};

enum class HapticPattern : uint8_t {
  kNone = 0,
  kShort1 = 1,        // Move mode active / Fold-arm locked
  kShort2 = 2,        // Work mode active / Fold-arm enabled
  kWeakShort1 = 3,    // Gesture step succeeded / Work base linkage OFF
  kWeakShort2 = 4,    // Work base linkage ON (double light short pulse)
  kStrongShort2 = 5,  // Rejected / Limit / Unreachable (stronger double short pulse)
  kLong1 = 6,         // Soft stop / Tracking loss / Comm fault
};

enum VoiceCode : uint32_t {
  kVoiceNone = 0,
  kVoiceReadyWork = 102,
  kVoiceModeMove = 103,
  kVoiceModeWork = 104,
  kVoiceBaseLinkageOn = 105,
  kVoiceBaseLinkageOff = 106,
  kVoiceFoldArmOn = 107,
  kVoiceFoldArmLocked = 108,
  kVoiceCalibrationFailed = 201,
  kVoiceUnlockFailed = 202,
  kVoiceBaseNotStopped = 203,
  kVoiceNeedWorkMode = 204,
  kVoiceNeedSideGrip = 205,
  kVoiceSoftStop = 301,
  kVoiceCommLost = 303,
  kVoiceTrackingLostLeft = 304,
  kVoiceTrackingLostRight = 305,
  kVoiceTrackingLostHead = 306,
  kVoiceCommRecovered = 307,
  kVoiceTrackingRecovered = 308,
};

struct HapticSignal {
  HapticHand hand{HapticHand::kBoth};
  HapticPattern pattern{HapticPattern::kNone};
  float amplitude{0.65f};
  uint16_t pulse_ms{70};
  uint16_t gap_ms{70};
  uint8_t pulse_count{1};
  uint8_t priority{0};  // 0=confirm, 1=warn/reject, 2=fault
  std::string reason;
  uint32_t voice_code{kVoiceNone};
  bool voice_interrupt{false};
  uint32_t voice_ttl_ms{2000};

  HapticSignal withVoice(uint32_t code, bool interrupt = false, uint32_t ttl_ms = 2000) const {
    HapticSignal copy = *this;
    copy.voice_code = code;
    copy.voice_interrupt = interrupt;
    copy.voice_ttl_ms = ttl_ms;
    return copy;
  }

  static HapticSignal voiceOnly(uint32_t code, uint8_t prio, bool interrupt, std::string tag,
                                uint32_t ttl_ms = 2000) {
    return {HapticHand::kBoth, HapticPattern::kNone, 0.0f, 0, 0, 0, prio, std::move(tag),
            code, interrupt, ttl_ms};
  }
  static HapticSignal confirmShort1(HapticHand h, std::string tag) {
    return {h, HapticPattern::kShort1, 0.65f, 70, 0, 1, 0, std::move(tag)};
  }
  static HapticSignal confirmShort2(HapticHand h, std::string tag) {
    return {h, HapticPattern::kShort2, 0.65f, 70, 70, 2, 0, std::move(tag)};
  }
  static HapticSignal weakShort1(HapticHand h, std::string tag) {
    return {h, HapticPattern::kWeakShort1, 0.35f, 50, 0, 1, 0, std::move(tag)};
  }
  static HapticSignal weakShort2(HapticHand h, std::string tag) {
    return {h, HapticPattern::kWeakShort2, 0.35f, 50, 60, 2, 0, std::move(tag)};
  }
  static HapticSignal rejectOrLimit(HapticHand h, std::string tag) {
    return {h, HapticPattern::kStrongShort2, 0.78f, 65, 60, 2, 1, std::move(tag)};
  }
  static HapticSignal faultLong1(HapticHand h, std::string tag) {
    return {h, HapticPattern::kLong1, 0.95f, 380, 0, 1, 2, std::move(tag)};
  }
};

// Source-side per-voice_code 3.0 s debounce for failure prompts (201~205).
// State switches (102~108) and faults/recoveries (301~308) are never throttled here.
class VoiceRejectThrottle {
 public:
  static constexpr double kDefaultIntervalS = 3.0;
  explicit VoiceRejectThrottle(double interval_s = kDefaultIntervalS) : interval_s_(interval_s) {}

  void reset() { last_ns_.fill(0); }

  uint32_t filter(uint32_t voice_code, int64_t now_ns) {
    if (voice_code < kVoiceCalibrationFailed || voice_code > kVoiceNeedSideGrip) {
      return voice_code;
    }
    const size_t idx = static_cast<size_t>(voice_code - kVoiceCalibrationFailed);
    if (last_ns_[idx] != 0 && (now_ns - last_ns_[idx]) * 1e-9 < interval_s_) {
      return kVoiceNone;
    }
    last_ns_[idx] = now_ns;
    return voice_code;
  }

 private:
  double interval_s_{kDefaultIntervalS};
  std::array<int64_t, 5> last_ns_{{0, 0, 0, 0, 0}};
};

// Per-channel tracking loss/recovery voice detector (Quest UDP 15170 protocol):
//   304/305/306: left/right/head tracking invalid continuously >= 0.35 s (priority=2, interrupt=true)
//   308: all three channels valid again ONLY after at least one of 304~306 fired (priority=2, interrupt=false)
class TrackingVoiceTracker {
 public:
  static constexpr double kDefaultLossThresholdS = 0.35;
  explicit TrackingVoiceTracker(double loss_threshold_s = kDefaultLossThresholdS)
      : loss_threshold_s_(loss_threshold_s) {}

  void reset() {
    loss_start_ns_.fill(0);
    loss_announced_.fill(false);
    any_loss_announced_ = false;
  }

  void clearPendingLossStarts() { loss_start_ns_.fill(0); }

  void step(const std::array<bool, 3>& pose_valid, int64_t now_ns,
            std::vector<HapticSignal>& out) {
    static constexpr std::array<uint32_t, 3> kLossCodes = {
        kVoiceTrackingLostLeft, kVoiceTrackingLostRight, kVoiceTrackingLostHead};
    static constexpr std::array<const char*, 3> kLossReasons = {
        "tracking_loss_left", "tracking_loss_right", "tracking_loss_head"};
    for (int i = 0; i < 3; ++i) {
      if (pose_valid[i]) {
        loss_start_ns_[i] = 0;
      } else if (loss_start_ns_[i] == 0) {
        loss_start_ns_[i] = now_ns;
      } else if (!loss_announced_[i] &&
                 (now_ns - loss_start_ns_[i]) * 1e-9 >= loss_threshold_s_) {
        loss_announced_[i] = true;
        any_loss_announced_ = true;
        out.push_back(HapticSignal::voiceOnly(
            kLossCodes[i], /*prio=*/2, /*interrupt=*/true, kLossReasons[i]));
      }
    }
    if (any_loss_announced_ && pose_valid[0] && pose_valid[1] && pose_valid[2]) {
      any_loss_announced_ = false;
      loss_announced_.fill(false);
      loss_start_ns_.fill(0);
      out.push_back(HapticSignal::voiceOnly(
          kVoiceTrackingRecovered, /*prio=*/2, /*interrupt=*/false, "tracking_recovered"));
    }
  }

  bool anyLossAnnounced() const { return any_loss_announced_; }

 private:
  double loss_threshold_s_{kDefaultLossThresholdS};
  std::array<int64_t, 3> loss_start_ns_{{0, 0, 0}};
  std::array<bool, 3> loss_announced_{{false, false, false}};
  bool any_loss_announced_{false};
};

struct DualModeButtons {
  double left_x{0.}, left_y{0.}, left_trigger{0.}, left_grip{0.};
  bool x_pressed{false}, y_pressed{false}, x_touched{false}, y_touched{false};
  double right_x{0.}, right_y{0.}, right_trigger{0.}, right_grip{0.};
  bool a_pressed{false}, b_pressed{false}, a_touched{false}, b_touched{false};
};

struct DualModeConfig {
  TeleopMode teleop_mode{TeleopMode::kAbsolute};
  bool pico_compat_y_trigger_toggle{true};  // Legacy PICO Y + right_trigger only when !both_grips
  bool enable_vr_stop_robot{true};
  bool enable_reachability_base{false};
  bool default_work_base_linkage_enabled{false};  // Work-mode base auto-linkage defaults to OFF
  bool default_fold_arm_enabled{false};           // Optional startup waist/fold-arm unlocked state
  bool torso_single_grip_allowed{false};          // Allow waist follow when at least one side grip is held
  bool hold_on_stream_loss{false};                // Disabled by default: stream/FOV drops hold locally & auto-resume without CONTROL_HOLD
  double grip_engage_threshold{0.55};
  double grip_release_threshold{0.45};
  double stick_deadzone{0.08};
  double manual_lift_speed_m_s{0.14};
  double gesture_touch_dwell_s{0.25};
  double y_click_max_duration_s{3.50};
  double x_click_max_duration_s{3.50};
  double reject_rate_limit_s{0.50};
};

struct DualModeOutput {
  bool engage_requested{false};     // 01: X + A (absolute) or Side Grip rising edge (incremental) -> start session
  bool reset_requested{false};      // 01: X + A while active in absolute mode -> smooth joint-space reset (CONTROL_PREPARE)
  bool soft_stop_triggered{false};  // 06: X + Y rising edge -> publish /stop_robot immediately
  bool fault_hold_triggered{false}; // Stream gap / tracking loss / recenter / restart during session

  OperationMode mode{OperationMode::kWork};
  bool mode_changed{false};
  bool fold_arm_enabled{false};            // User's work-mode fold-arm state (true = following + lift allowed)
  bool work_base_linkage_enabled{false};   // 03: User's work-mode base linkage switch (default false, toggled by both_grips + X click)
  bool torso_live_enabled{false};          // Effective torso follow this tick (false in Move or when !both_grips)

  std::array<bool, 2> arm_authorized{{false, false}};  // 05: each side's grip authorizes that arm
  bool both_grips_authorized{false};                   // 03/04: both side grips held

  // Base control outputs
  bool drive_base_manual{false};    // Move mode + both_grips + reachability_base enabled
  bool allow_base_auto_ik{false};   // Work mode + work_base_linkage_enabled + both_grips + reachability_base enabled
  std::array<double, 3> raw_base_stick{{0., 0., 0.}};  // [vx_norm, vy_norm, wz_norm]

  // Fold-arm manual lift velocity (m/s, +Z up / -Z down) active in Work + fold_arm_enabled + both_grips
  double manual_lift_vz{0.};

  // 05: Edge-triggered dexhand gesture step (+1 next via Y+A touch, -1 prev via Y+B touch, 0 none)
  int8_t gesture_step_request{0};

  std::vector<HapticSignal> haptics;
};

// Pure state machine for the official PICO 4 / Quest 3 dual-mode grip keymap:
//   01 Startup/Prepare : X + A simultaneous  (default: Work mode + Fold-arm locked + Base linkage OFF;
//                                             side Grip deadman still keeps arms stationary until Grip is held)
//   02 Mode Switch     : B click             (Work <-> Move; requires stopped base & centered sticks)
//   03 Base Control    : both_grips deadman; Move=left stick XY + right stick X;
//                        Work=both_grips + X click toggles work-mode base auto-linkage (default OFF;
//                             ON -> both hands weak short 2; OFF -> both hands weak short 1)
//   04 Fold-Arm        : Work + both_grips + Y click (priority over PICO Y+right_trigger compat);
//                        Work + fold enabled + both_grips + right stick Y = vertical lift (rebase on center)
//   05 Arms & Gripper  : per-side grip authorizes that arm; release holds posture & grasp;
//                        both_grips + Y&A touch = next gesture, both_grips + Y&B touch = prev gesture
//   06 Stop & Fault    : X + Y = soft stop (/stop_robot); tracking loss / comm fault = both hands long 1 + hold
class DualModeKeymap {
 public:
  explicit DualModeKeymap(DualModeConfig cfg = {})
      : cfg_(cfg),
        fold_arm_enabled_(cfg.default_fold_arm_enabled),
        work_base_linkage_enabled_(cfg.default_work_base_linkage_enabled) {}

  void resetForNewSession(bool preserve_fold_arm = false) {
    mode_ = OperationMode::kWork;
    if (!preserve_fold_arm) {
      fold_arm_enabled_ = cfg_.default_fold_arm_enabled;
    }
    work_base_linkage_enabled_ = cfg_.default_work_base_linkage_enabled;
    b_click_clean_ = false;
    x_click_clean_ = false;
    x_no_grip_clean_ = false;
    y_click_clean_ = false;
    y_no_grip_clean_ = false;
    gesture_latched_ = false;
    gesture_dir_ = 0;
    gesture_start_ns_ = 0;
    startup_chord_held_ = true;
    tracking_fault_latched_ = false;
    last_chord_x_ns_ = 0;
    last_chord_a_ns_ = 0;
    asym_hold_hand_ = 0;
    asym_hold_start_ns_ = 0;
    drive_stick_pushed_prev_ = false;
    lift_stick_pushed_prev_ = false;
    trigger_pushed_prev_.fill(false);
    triggers_released_after_engage_ = false;
  }

  // 会话显式结束或重启时的彻底清态：不预置 startup_chord_held_，并清零全部按键前态，
  // 避免新会话首帧吞掉 X+Y 软急停、阻塞增量模式握把激活或锁死首拍异步 X+A 解锁。
  void resetOnSessionEnd() {
    resetForNewSession(/*preserve_fold_arm=*/false);
    startup_chord_held_ = false;
    grip_held_.fill(false);
    xy_prev_ = false;
    prepare_prev_ = false;
    prepare_consumed_ = false;
    b_prev_ = false;
    x_prev_ = false;
    y_prev_ = false;
    pico_compat_prev_ = false;
    any_grip_prev_ = false;
    lift_rejected_prev_ = false;
    x_press_ns_ = 0;
    y_press_ns_ = 0;
    last_reject_ns_ = 0;
  }

  void clearPendingClicks() {
    b_click_clean_ = false;
    x_click_clean_ = false;
    x_no_grip_clean_ = false;
    y_click_clean_ = false;
    y_no_grip_clean_ = false;
    gesture_latched_ = false;
    gesture_dir_ = 0;
    gesture_start_ns_ = 0;
    asym_hold_hand_ = 0;
    asym_hold_start_ns_ = 0;
  }

  OperationMode mode() const { return mode_; }
  bool foldArmEnabled() const { return fold_arm_enabled_; }
  bool workBaseLinkageEnabled() const { return work_base_linkage_enabled_; }

  DualModeOutput step(const DualModeButtons& b, int64_t now_ns, bool active, bool session_started,
                      bool interrupted, bool hmd_valid, bool base_moving,
                      bool controllers_tracking_valid = true, bool is_comm_gap = false,
                      bool left_pose_valid = true, bool right_pose_valid = true) {
    DualModeOutput out;

    // 1. Schmitt-trigger grip deadman per side.
    const std::array<double, 2> grips{{b.left_grip, b.right_grip}};
    for (int a = 0; a < 2; ++a) {
      if (grip_held_[a]) grip_held_[a] = grips[a] >= cfg_.grip_release_threshold;
      else grip_held_[a] = grips[a] > cfg_.grip_engage_threshold;
    }
    const bool both_grips = grip_held_[0] && grip_held_[1];
    const bool any_grip = grip_held_[0] || grip_held_[1];
    out.arm_authorized = grip_held_;
    out.both_grips_authorized = both_grips;

    // 2. Highest priority: 06 Soft Stop (X + Y) — never waits for haptics.
    const bool xy = b.x_pressed && b.y_pressed;
    const bool stop = cfg_.enable_vr_stop_robot && xy;
    if (stop && !xy_prev_) {
      out.soft_stop_triggered = true;
      out.haptics.push_back(
          HapticSignal::faultLong1(HapticHand::kBoth, "soft_stop")
              .withVoice(kVoiceSoftStop, /*interrupt=*/true));
    }

    const bool pose_lost_while_active = active && (!hmd_valid || !controllers_tracking_valid);
    if (cfg_.hold_on_stream_loss) {
      // 仅在处于控制态（active）时触发新的断流/失追故障长震；已由显式 END 安全停在 CONTROL_HOLD 时不误报。
      if (active && (interrupted || pose_lost_while_active) && !stop) {
        out.fault_hold_triggered = true;
        if (!tracking_fault_latched_) {
          tracking_fault_latched_ = true;
          out.haptics.push_back(
              HapticSignal::faultLong1(HapticHand::kBoth, is_comm_gap ? "comm_fault" : "tracking_loss"));
        }
      } else if (!interrupted && hmd_valid && controllers_tracking_valid) {
        tracking_fault_latched_ = false;
      }
    } else {
      tracking_fault_latched_ = false;
    }

    // 3. 01 Startup & Reset:
    // - Absolute mode: simultaneous X + A starts when !active and resets (CONTROL_PREPARE) when active,
    //   with symmetric 160 ms two-hand skew grace (allows natural resting palm/side grip; both-grips+X
    //   never collides with A because stop/B/Y are excluded and startup_chord_held_ guards re-triggers).
    // - Chest-mount asymmetric-FOV single-hand hold fallback (0.18 s): when one controller is outside
    //   Quest FOV (QRT1 zeroes buttons on untracked hands), holding X (when right is lost) or A (when
    //   left is lost) continuously for 0.18 s (unless holding both grips during active control) cleanly
    //   engages or resets on a normal press!
    // - Incremental mode: squeezing either Side Grip starts directly when !active; X + A triggers reset.
    // - Tracks prepare_consumed_ instead of raw prepare_prev_ AND does not latch on transient HMD/base_moving
    //   so holding X+A through a brief flicker or chassis settle succeeds immediately.
    const bool stream_ok_for_cmd = !cfg_.hold_on_stream_loss || !interrupted;
    const bool exact_prepare_chord = b.x_pressed && b.a_pressed && !b.y_pressed && !b.b_pressed;
    constexpr int64_t kChordSkewNs = 160'000'000LL;
    const bool allow_chord_skew =
        !stop && !b.y_pressed && !b.b_pressed && cfg_.teleop_mode == TeleopMode::kAbsolute &&
        !startup_chord_held_;
    bool skew_prepare_chord = false;
    if (allow_chord_skew) {
      if (b.x_pressed && !b.a_pressed) {
        last_chord_x_ns_ = now_ns;
        if (last_chord_a_ns_ > 0 && (now_ns - last_chord_a_ns_) <= kChordSkewNs) {
          skew_prepare_chord = true;
        }
      } else if (b.a_pressed && !b.x_pressed) {
        last_chord_a_ns_ = now_ns;
        if (last_chord_x_ns_ > 0 && (now_ns - last_chord_x_ns_) <= kChordSkewNs) {
          skew_prepare_chord = true;
        }
      }
    } else {
      last_chord_x_ns_ = 0;
      last_chord_a_ns_ = 0;
    }

    constexpr int64_t kAsymFovHoldNs = 180'000'000LL;
    const bool asym_x_hold = b.x_pressed && !b.a_pressed && left_pose_valid && !right_pose_valid &&
                             (!active || !both_grips);
    const bool asym_a_hold = b.a_pressed && !b.x_pressed && right_pose_valid && !left_pose_valid &&
                             (!active || !b.y_touched);
    const int8_t asym_hand =
        (!stop && cfg_.teleop_mode == TeleopMode::kAbsolute &&
         !b.y_pressed && !b.b_pressed && !startup_chord_held_)
            ? (asym_x_hold ? 1 : (asym_a_hold ? 2 : 0))
            : 0;
    bool asym_prepare_chord = false;
    if (asym_hand != 0) {
      if (asym_hand != asym_hold_hand_) {
        asym_hold_hand_ = asym_hand;
        asym_hold_start_ns_ = now_ns;
      } else if (asym_hold_start_ns_ > 0 && (now_ns - asym_hold_start_ns_) >= kAsymFovHoldNs) {
        asym_prepare_chord = true;
      }
    } else {
      asym_hold_hand_ = 0;
      asym_hold_start_ns_ = 0;
    }

    const bool prepare_chord = exact_prepare_chord || skew_prepare_chord || asym_prepare_chord;
    if (!prepare_chord) {
      prepare_consumed_ = false;
    }
    if (cfg_.teleop_mode == TeleopMode::kAbsolute) {
      if (!stop && prepare_chord && !prepare_consumed_) {
        if (!stream_ok_for_cmd || !hmd_valid || base_moving) {
          // Do NOT latch prepare_consumed_ so holding X+A across a brief HMD flicker or chassis settle succeeds immediately.
          const uint32_t reject_voice =
              !hmd_valid ? kVoiceCalibrationFailed
                         : (!active ? kVoiceUnlockFailed
                                    : (base_moving ? kVoiceBaseNotStopped : kVoiceNone));
          emitRejectRateLimited(out.haptics, now_ns, HapticHand::kBoth, "prepare_rejected",
                                reject_voice);
        } else if (!active) {
          prepare_consumed_ = true;
          last_chord_x_ns_ = 0;
          last_chord_a_ns_ = 0;
          x_click_clean_ = false;
          x_no_grip_clean_ = false;
          startup_chord_held_ = true;
          out.engage_requested = true;
        } else {
          prepare_consumed_ = true;
          last_chord_x_ns_ = 0;
          last_chord_a_ns_ = 0;
          x_click_clean_ = false;
          x_no_grip_clean_ = false;
          out.reset_requested = true;
        }
      }
    } else {
      if (!stop && exact_prepare_chord && !prepare_consumed_) {
        if (!stream_ok_for_cmd || !hmd_valid || base_moving) {
          const uint32_t reject_voice =
              !hmd_valid ? kVoiceCalibrationFailed
                         : (base_moving ? kVoiceBaseNotStopped : kVoiceNone);
          emitRejectRateLimited(out.haptics, now_ns, HapticHand::kBoth, "prepare_rejected",
                                reject_voice);
        } else {
          prepare_consumed_ = true;
          out.reset_requested = true;
        }
      } else if (!stop && stream_ok_for_cmd && hmd_valid && controllers_tracking_valid &&
                 !active && !b.x_pressed && !b.a_pressed && any_grip && !any_grip_prev_) {
        if (base_moving) {
          emitRejectRateLimited(out.haptics, now_ns, HapticHand::kBoth, "prepare_rejected",
                                kVoiceUnlockFailed);
        } else {
          out.engage_requested = true;
        }
      }
    }

    if (interrupted) {
      b_click_clean_ = false;
      x_click_clean_ = false;
      x_no_grip_clean_ = false;
      y_click_clean_ = false;
      y_no_grip_clean_ = false;
      gesture_dir_ = 0;
      gesture_start_ns_ = 0;
      gesture_latched_ = false;
    }

    // Clear transient latches when stopped or inactive (or on stream/pose loss when hold_on_stream_loss is enabled).
    const bool abort_inputs =
        stop || !active ||
        (cfg_.hold_on_stream_loss && (interrupted || !hmd_valid || !controllers_tracking_valid));
    if (abort_inputs) {
      b_click_clean_ = false;
      x_click_clean_ = false;
      x_no_grip_clean_ = false;
      y_click_clean_ = false;
      y_no_grip_clean_ = false;
      gesture_dir_ = 0;
      gesture_start_ns_ = 0;
      gesture_latched_ = false;
      if (!b.x_pressed && !b.a_pressed) {
        startup_chord_held_ = false;
      }
      drive_stick_pushed_prev_ = false;
      lift_stick_pushed_prev_ = false;
      trigger_pushed_prev_.fill(false);
      updatePrev(b, xy, prepare_chord, false, any_grip);
      out.mode = mode_;
      out.fold_arm_enabled = fold_arm_enabled_;
      out.work_base_linkage_enabled = work_base_linkage_enabled_;
      return out;
    }

    if (startup_chord_held_) {
      if (!b.x_pressed && !b.a_pressed) {
        startup_chord_held_ = false;
      }
    }

    // 4. 05 Dexhand gesture touch chord: both_grips + pure capacitive (Y & A touch -> +1,
    // Y & B touch -> -1) WITHOUT physically pressing Y. Physical Y press always owns
    // waist/fold-arm toggle so a resting right thumb on A/B never swallows waist unlock.
    const bool y_touch_only = b.y_touched && !b.y_pressed;
    const bool a_touch_only = b.a_touched && !b.b_touched;
    const bool b_touch_only = b.b_touched && !b.a_touched;
    int8_t touch_dir = 0;
    if (both_grips && !startup_chord_held_ && y_touch_only && !b.x_pressed) {
      if (a_touch_only) touch_dir = 1;
      else if (b_touch_only) touch_dir = -1;
    }
    if (touch_dir != 0) {
      if (touch_dir != gesture_dir_) {
        gesture_dir_ = touch_dir;
        gesture_start_ns_ = now_ns;
        gesture_latched_ = false;
      } else if (!gesture_latched_ &&
                 (now_ns - gesture_start_ns_) * 1e-9 >= cfg_.gesture_touch_dwell_s) {
        out.gesture_step_request = touch_dir;
        gesture_latched_ = true;
        b_click_clean_ = false;
      }
    } else {
      gesture_dir_ = 0;
      gesture_start_ns_ = 0;
      gesture_latched_ = false;
    }

    // 5. 02 Operation Mode Switch: clean B click (Work <-> Move).
    // Requires base stopped & drive sticks centered; otherwise rejects with haptic warning.
    const bool drive_sticks_centered =
        std::abs(b.left_x) <= cfg_.stick_deadzone &&
        std::abs(b.left_y) <= cfg_.stick_deadzone &&
        std::abs(b.right_x) <= cfg_.stick_deadzone;
    const bool b_only = b.b_pressed && !b.x_pressed && !b.y_pressed && !b.a_pressed &&
                        !b.y_touched && !startup_chord_held_;
    if (b_only && !b_prev_) {
      b_click_clean_ = true;
    } else if (b.b_pressed && !b_only) {
      b_click_clean_ = false;
    } else if (!b.b_pressed && b_click_clean_) {
      b_click_clean_ = false;
      if (base_moving || !drive_sticks_centered) {
        emitRejectRateLimited(out.haptics, now_ns, HapticHand::kBoth, "mode_rejected",
                              base_moving ? kVoiceBaseNotStopped : kVoiceNone);
      } else {
        mode_ = (mode_ == OperationMode::kWork) ? OperationMode::kMove : OperationMode::kWork;
        out.mode_changed = true;
        if (mode_ == OperationMode::kMove) {
          out.haptics.push_back(
              HapticSignal::confirmShort1(HapticHand::kBoth, "mode_move")
                  .withVoice(kVoiceModeMove));
        } else {
          out.haptics.push_back(
              HapticSignal::confirmShort2(HapticHand::kBoth, "mode_work")
                  .withVoice(kVoiceModeWork));
        }
      }
    }

    // 6a. 03 Work-Mode Base Linkage Switch: Work + both_grips + clean X press/release.
    // Strictly isolated from X + A (engage/recalibrate) and X + Y (soft stop).
    // Gives generous hold window (x_click_max_duration_s = 3.5s) and explicit rejection
    // haptics (never silently swallows an over-held or grip-missing X attempt).
    const bool x_only =
        b.x_pressed && !b.y_pressed && !b.a_pressed && !b.b_pressed &&
        !gesture_latched_ && !startup_chord_held_;
    const bool x_only_under_grips = both_grips && x_only;
    if (x_only_under_grips && !x_prev_) {
      x_click_clean_ = true;
      x_no_grip_clean_ = false;
      x_press_ns_ = now_ns;
    } else if (x_only && !both_grips && right_pose_valid && !x_prev_ && cfg_.enable_reachability_base) {
      x_no_grip_clean_ = true;
      x_click_clean_ = false;
    } else if (b.x_pressed && !x_only_under_grips) {
      x_click_clean_ = false;
      if (!x_only || both_grips || !right_pose_valid) {
        x_no_grip_clean_ = false;
      }
    } else if (!b.x_pressed && x_click_clean_) {
      const double held_s = (now_ns - x_press_ns_) * 1e-9;
      x_click_clean_ = false;
      if (held_s <= cfg_.x_click_max_duration_s) {
        if (mode_ == OperationMode::kWork) {
          if (base_moving) {
            emitRejectRateLimited(out.haptics, now_ns, HapticHand::kBoth,
                                  "base_linkage_base_moving", kVoiceBaseNotStopped);
          } else {
            work_base_linkage_enabled_ = !work_base_linkage_enabled_;
            out.haptics.push_back(
                work_base_linkage_enabled_
                    ? HapticSignal::weakShort2(HapticHand::kBoth, "base_linkage_on")
                          .withVoice(kVoiceBaseLinkageOn)
                    : HapticSignal::weakShort1(HapticHand::kBoth, "base_linkage_off")
                          .withVoice(kVoiceBaseLinkageOff));
          }
        } else {
          emitRejectRateLimited(out.haptics, now_ns, HapticHand::kBoth, "base_linkage_rejected",
                                kVoiceNeedWorkMode);
        }
      } else {
        emitRejectRateLimited(out.haptics, now_ns, HapticHand::kBoth, "base_linkage_hold_too_long");
      }
    } else if (!b.x_pressed && x_no_grip_clean_) {
      x_no_grip_clean_ = false;
      emitRejectRateLimited(out.haptics, now_ns, HapticHand::kBoth, "base_linkage_need_both_grips",
                            mode_ == OperationMode::kWork ? kVoiceNeedSideGrip
                                                          : kVoiceNeedWorkMode);
    }

    // 6b. 04 Fold-Arm Toggle:
    // Priority rule: when both_grips are held, physical Y press/release ALWAYS owns waist/fold-arm
    // toggle (immune to capacitive A/B thumb rest and gesture_latched_, with generous 3.5s hold
    // window and explicit rejection haptics matching X base-linkage toggle).
    const bool y_only =
        b.y_pressed && !b.x_pressed && !b.a_pressed && !b.b_pressed && !startup_chord_held_;
    const bool y_only_under_grips = both_grips && y_only;
    const bool y_pico_compat_now =
        cfg_.pico_compat_y_trigger_toggle && !both_grips && b.right_trigger > 0.5 && y_only;
    if (y_only_under_grips && !y_prev_) {
      y_click_clean_ = true;
      y_no_grip_clean_ = false;
      y_press_ns_ = now_ns;
    } else if (y_only && !both_grips && !y_pico_compat_now && !y_prev_) {
      y_no_grip_clean_ = true;
      y_click_clean_ = false;
    } else if (b.y_pressed && !y_only_under_grips) {
      y_click_clean_ = false;
      if (!y_only || both_grips || y_pico_compat_now) {
        y_no_grip_clean_ = false;
      }
    } else if (!b.y_pressed && y_click_clean_) {
      const double held_s = (now_ns - y_press_ns_) * 1e-9;
      y_click_clean_ = false;
      if (held_s <= cfg_.y_click_max_duration_s) {
        if (mode_ == OperationMode::kWork) {
          fold_arm_enabled_ = !fold_arm_enabled_;
          out.haptics.push_back(
              fold_arm_enabled_
                  ? HapticSignal::confirmShort2(HapticHand::kLeft, "fold_enabled")
                        .withVoice(kVoiceFoldArmOn)
                  : HapticSignal::confirmShort1(HapticHand::kLeft, "fold_locked")
                        .withVoice(kVoiceFoldArmLocked));
        } else {
          // Fold-arm stays frozen in Move mode.
          emitRejectRateLimited(out.haptics, now_ns, HapticHand::kBoth, "fold_rejected",
                                kVoiceNeedWorkMode);
        }
      } else {
        emitRejectRateLimited(out.haptics, now_ns, HapticHand::kBoth, "fold_hold_too_long");
      }
    } else if (!b.y_pressed && y_no_grip_clean_) {
      y_no_grip_clean_ = false;
      emitRejectRateLimited(out.haptics, now_ns, HapticHand::kBoth, "fold_need_both_grips",
                            mode_ == OperationMode::kWork ? kVoiceNeedSideGrip
                                                          : kVoiceNeedWorkMode);
    }

    // Legacy PICO compat switch (06: Y + right front trigger), active ONLY when !both_grips
    // so grasping an object with right front trigger during both_grips never conflicts with Y click.
    const bool pico_compat = cfg_.pico_compat_y_trigger_toggle && !both_grips &&
                             b.right_trigger > 0.5 && b.y_pressed && !b.x_pressed &&
                             !b.a_pressed && !b.b_pressed && !startup_chord_held_;
    if (pico_compat && !pico_compat_prev_) {
      if (mode_ == OperationMode::kWork) {
        fold_arm_enabled_ = !fold_arm_enabled_;
        out.haptics.push_back(
            fold_arm_enabled_
                ? HapticSignal::confirmShort2(HapticHand::kLeft, "fold_enabled")
                      .withVoice(kVoiceFoldArmOn)
                : HapticSignal::confirmShort1(HapticHand::kLeft, "fold_locked")
                      .withVoice(kVoiceFoldArmLocked));
      } else {
        emitRejectRateLimited(out.haptics, now_ns, HapticHand::kBoth, "fold_rejected",
                              kVoiceNeedWorkMode);
      }
    }

    // 7. 03 Base Control & 04 Fold-Arm Manual Lift outputs.
    out.mode = mode_;
    out.fold_arm_enabled = fold_arm_enabled_;
    out.work_base_linkage_enabled = work_base_linkage_enabled_;

    if (mode_ == OperationMode::kMove) {
      // Move mode: fold-arm holds current posture; both_grips enables joystick base driving.
      out.torso_live_enabled = false;
      out.drive_base_manual = cfg_.enable_reachability_base && both_grips;
      out.allow_base_auto_ik = false;
      if (out.drive_base_manual) {
        out.raw_base_stick = {{b.left_y, -b.left_x, -b.right_x}};
      }
    } else {
      // Work mode: left stick & right X do NOT drive base; both_grips authorizes auto-IK base
      // ONLY when work_base_linkage_enabled_ has been toggled ON via both_grips + X click.
      const bool torso_grip_ok = cfg_.torso_single_grip_allowed ? any_grip : both_grips;
      out.drive_base_manual = false;
      out.allow_base_auto_ik = cfg_.enable_reachability_base && work_base_linkage_enabled_ && both_grips;
      out.torso_live_enabled = fold_arm_enabled_ && torso_grip_ok;
      if (torso_grip_ok && std::abs(b.right_y) > cfg_.stick_deadzone) {
        if (fold_arm_enabled_) {
          // Smooth deadzone-rescaled velocity in [-manual_lift_speed_m_s, +manual_lift_speed_m_s].
          const double mag = (std::abs(b.right_y) - cfg_.stick_deadzone) /
                             std::max(1.0 - cfg_.stick_deadzone, 1e-6);
          out.manual_lift_vz = std::copysign(std::clamp(mag, 0.0, 1.0) * cfg_.manual_lift_speed_m_s,
                                             b.right_y);
        } else if (both_grips && std::abs(b.right_y) > 0.75 && !lift_rejected_prev_) {
          emitRejectRateLimited(out.haptics, now_ns, HapticHand::kBoth, "fold_rejected");
        }
      }
    }
    lift_rejected_prev_ = (mode_ == OperationMode::kWork && both_grips && !fold_arm_enabled_ &&
                           std::abs(b.right_y) > 0.75);

    // 8. Voice-only guidance (205: need corresponding side grip) when operator issues an active
    //    control command (drive stick, lift stick, or per-side gripper trigger) on a rising edge
    //    without holding the required side grip(s). Releasing a grip while already pushing a stick
    //    never triggers 205; source-side 3s debounce in RigidMapperNode prevents repetition.
    const bool any_face_btn = b.x_pressed || b.y_pressed || b.a_pressed || b.b_pressed;
    const double drive_mag = std::max({std::abs(b.left_x), std::abs(b.left_y), std::abs(b.right_x)});
    const bool drive_stick_pushed =
        drive_stick_pushed_prev_ ? (drive_mag > 0.35) : (drive_mag > 0.65);
    if (mode_ == OperationMode::kMove && cfg_.enable_reachability_base && !both_grips &&
        !startup_chord_held_ && !any_face_btn && drive_stick_pushed && !drive_stick_pushed_prev_) {
      out.haptics.push_back(HapticSignal::voiceOnly(
          kVoiceNeedSideGrip, /*prio=*/1, /*interrupt=*/false, "base_drive_need_both_grips"));
    }
    drive_stick_pushed_prev_ = drive_stick_pushed;

    const bool torso_grip_ok_now = cfg_.torso_single_grip_allowed ? any_grip : both_grips;
    const double lift_mag = std::abs(b.right_y);
    const bool lift_stick_pushed =
        lift_stick_pushed_prev_ ? (lift_mag > 0.40) : (lift_mag > 0.75);
    if (mode_ == OperationMode::kWork && fold_arm_enabled_ && !torso_grip_ok_now &&
        !startup_chord_held_ && !any_face_btn && lift_stick_pushed && !lift_stick_pushed_prev_) {
      out.haptics.push_back(HapticSignal::voiceOnly(
          kVoiceNeedSideGrip, /*prio=*/1, /*interrupt=*/false, "lift_need_both_grips"));
    }
    lift_stick_pushed_prev_ = lift_stick_pushed;

    const std::array<double, 2> trig_vals = {{b.left_trigger, b.right_trigger}};
    const std::array<bool, 2> trigger_pushed = {{
        trigger_pushed_prev_[0] ? (trig_vals[0] > 0.35) : (trig_vals[0] > 0.65),
        trigger_pushed_prev_[1] ? (trig_vals[1] > 0.35) : (trig_vals[1] > 0.65),
    }};
    if (!triggers_released_after_engage_) {
      if (b.left_trigger <= 0.5 && b.right_trigger <= 0.5) {
        triggers_released_after_engage_ = true;
      }
    } else if (!startup_chord_held_ && !any_face_btn && !y_pico_compat_now && !pico_compat) {
      for (int side = 0; side < 2; ++side) {
        if (!grip_held_[side] && trigger_pushed[side] && !trigger_pushed_prev_[side]) {
          out.haptics.push_back(HapticSignal::voiceOnly(
              kVoiceNeedSideGrip, /*prio=*/1, /*interrupt=*/false,
              side == 0 ? "left_grip_required" : "right_grip_required"));
        }
      }
    }
    trigger_pushed_prev_ = trigger_pushed;

    updatePrev(b, xy, prepare_chord, pico_compat, any_grip);
    return out;
  }

 private:
  void updatePrev(const DualModeButtons& b, bool xy, bool prepare, bool pico_compat, bool any_grip) {
    xy_prev_ = xy;
    prepare_prev_ = prepare;
    b_prev_ = b.b_pressed;
    x_prev_ = b.x_pressed;
    y_prev_ = b.y_pressed;
    pico_compat_prev_ = pico_compat;
    any_grip_prev_ = any_grip;
  }

  void emitRejectRateLimited(std::vector<HapticSignal>& out, int64_t now_ns,
                             HapticHand hand, const char* reason,
                             uint32_t voice_code = kVoiceNone) {
    if (last_reject_ns_ != 0 && (now_ns - last_reject_ns_) * 1e-9 < cfg_.reject_rate_limit_s) {
      return;
    }
    last_reject_ns_ = now_ns;
    out.push_back(HapticSignal::rejectOrLimit(hand, reason).withVoice(voice_code));
  }

  DualModeConfig cfg_;
  OperationMode mode_{OperationMode::kWork};
  bool fold_arm_enabled_{false};
  bool work_base_linkage_enabled_{false};
  std::array<bool, 2> grip_held_{{false, false}};
  bool xy_prev_{false}, prepare_prev_{false}, prepare_consumed_{false}, b_prev_{false}, x_prev_{false}, y_prev_{false};
  int64_t last_chord_x_ns_{0};
  int64_t last_chord_a_ns_{0};
  int8_t asym_hold_hand_{0};
  int64_t asym_hold_start_ns_{0};
  bool pico_compat_prev_{false};
  bool any_grip_prev_{false};
  bool b_click_clean_{false}, x_click_clean_{false}, x_no_grip_clean_{false}, y_click_clean_{false}, y_no_grip_clean_{false};
  bool startup_chord_held_{false};
  bool tracking_fault_latched_{false};
  bool lift_rejected_prev_{false};
  int64_t x_press_ns_{0};
  int64_t y_press_ns_{0};
  int64_t last_reject_ns_{0};
  int8_t gesture_dir_{0};
  int64_t gesture_start_ns_{0};
  bool gesture_latched_{false};
  bool drive_stick_pushed_prev_{false};
  bool lift_stick_pushed_prev_{false};
  std::array<bool, 2> trigger_pushed_prev_{{false, false}};
  bool triggers_released_after_engage_{false};
};

}  // namespace rigid_teleop
