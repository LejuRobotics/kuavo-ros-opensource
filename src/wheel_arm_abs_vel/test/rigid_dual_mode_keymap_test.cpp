#include "wheel_arm_abs_vel/rigid_teleop/dual_mode_keymap.h"
#include "wheel_arm_abs_vel/rigid_teleop/mapper.h"
#include <cassert>
#include <cmath>
#include <iostream>

using namespace rigid_teleop;

int main() {
  DualModeConfig cfg;
  cfg.pico_compat_y_trigger_toggle = true;
  cfg.enable_vr_stop_robot = true;
  cfg.enable_reachability_base = true;
  cfg.stick_deadzone = 0.08;
  cfg.manual_lift_speed_m_s = 0.14;
  cfg.gesture_touch_dwell_s = 0.25;
  cfg.reject_rate_limit_s = 0.50;

  DualModeKeymap km(cfg);
  int64_t t_ns = 1'000'000'000LL;
  auto step = [&](const DualModeButtons& b, bool active, bool started,
                  bool interrupted = false, bool hmd = true, bool base_moving = false,
                  int64_t dt_ms = 20) {
    t_ns += dt_ms * 1'000'000LL;
    return km.step(b, t_ns, active, started, interrupted, hmd, base_moving);
  };

  // 01 Startup & Prepare: simultaneous X + A engages cleanly WITHOUT requiring side grips held;
  // arms remain safely unauthorized (arm_authorized=false) until side grips are squeezed!
  DualModeButtons b;
  b.x_pressed = true;
  auto o = step(b, false, false);
  assert(!o.engage_requested);  // single button X alone must NOT engage

  b.a_pressed = true;
  o = step(b, false, false);
  assert(o.engage_requested);
  assert(!o.arm_authorized[0] && !o.arm_authorized[1] && !o.both_grips_authorized);
  km.resetForNewSession();
  assert(km.mode() == OperationMode::kWork && !km.foldArmEnabled() && !km.workBaseLinkageEnabled());

  // Release X & A, then squeeze both grips -> Work mode + fold-arm locked + work base linkage OFF by default!
  b.x_pressed = false; b.a_pressed = false;
  b.left_grip = 1.0; b.right_grip = 1.0;
  o = step(b, true, true);
  assert(o.mode == OperationMode::kWork && !o.fold_arm_enabled && !o.torso_live_enabled);
  assert(o.both_grips_authorized && o.arm_authorized[0] && o.arm_authorized[1]);
  assert(!o.work_base_linkage_enabled && !o.allow_base_auto_ik && !o.drive_base_manual);

  // In Absolute mode, X + A while ALREADY active triggers Reset (reset_requested=true),
  // unless base_moving=true (rejected with warning haptic).
  b.left_grip = 0.0; b.right_grip = 0.0;
  step(b, true, true);
  b.x_pressed = true; b.a_pressed = true;
  o = step(b, true, true, false, true, /*base_moving=*/true, 600);
  assert(!o.reset_requested && !o.engage_requested);
  assert(o.haptics.size() == 1 && o.haptics[0].pattern == HapticPattern::kStrongShort2 &&
         o.haptics[0].reason == "prepare_rejected");
  b.x_pressed = false; b.a_pressed = false;
  step(b, true, true);

  b.x_pressed = true; b.a_pressed = true;
  o = step(b, true, true, false, true, /*base_moving=*/false, 600);
  assert(o.reset_requested && !o.engage_requested);
  b.x_pressed = false; b.a_pressed = false;
  // Once mapper transitions to CONTROL_PREPARE (active=false), X + A starts a fresh session again:
  step(b, false, true);
  b.x_pressed = true; b.a_pressed = true;
  o = step(b, false, true);
  assert(o.engage_requested && !o.reset_requested);
  km.resetForNewSession();
  b.x_pressed = false; b.a_pressed = false;
  b.left_grip = 1.0; b.right_grip = 1.0;
  o = step(b, true, true);

  // 03 Work-mode base linkage switch: both_grips + clean X click toggles ON (weak short 2) & OFF (weak short 1).
  b.x_pressed = true; step(b, true, true);
  b.x_pressed = false; o = step(b, true, true, false, true, false, 60);
  assert(o.work_base_linkage_enabled && o.allow_base_auto_ik);
  assert(o.haptics.size() == 1 && o.haptics[0].hand == HapticHand::kBoth &&
         o.haptics[0].pattern == HapticPattern::kWeakShort2 &&
         o.haptics[0].pulse_count == 2 && o.haptics[0].reason == "base_linkage_on");

  b.x_pressed = true; step(b, true, true);
  b.x_pressed = false; o = step(b, true, true, false, true, false, 60);
  assert(!o.work_base_linkage_enabled && !o.allow_base_auto_ik);
  assert(o.haptics.size() == 1 && o.haptics[0].hand == HapticHand::kBoth &&
         o.haptics[0].pattern == HapticPattern::kWeakShort1 &&
         o.haptics[0].pulse_count == 1 && o.haptics[0].reason == "base_linkage_off");

  // 02 Mode Switch via clean B press-release: rejected if base is moving or drive stick off-center.
  b.left_y = 0.5;
  b.b_pressed = true; step(b, true, true);
  b.b_pressed = false; o = step(b, true, true);
  assert(o.mode == OperationMode::kWork && !o.mode_changed);
  assert(o.haptics.size() == 1 && o.haptics[0].pattern == HapticPattern::kStrongShort2 &&
         o.haptics[0].reason == "mode_rejected");

  // Center sticks, stop base -> clean B click switches Work -> Move (short 1 pulse on both hands).
  b.left_y = 0.0;
  b.b_pressed = true; step(b, true, true);
  b.b_pressed = false; o = step(b, true, true, false, true, false, 600);
  assert(o.mode == OperationMode::kMove && o.mode_changed);
  assert(o.haptics.size() == 1 && o.haptics[0].hand == HapticHand::kBoth &&
         o.haptics[0].pattern == HapticPattern::kShort1 && o.haptics[0].reason == "mode_move");

  // 03 Base Control in Move mode: both_grips enables joystick driving; releasing one grip stops immediately!
  b.left_y = 0.8; b.left_x = -0.3; b.right_x = 0.4;
  o = step(b, true, true);
  assert(o.drive_base_manual && !o.allow_base_auto_ik && !o.torso_live_enabled);
  assert(std::abs(o.raw_base_stick[0] - 0.8) < 1e-12 &&
         std::abs(o.raw_base_stick[1] - 0.3) < 1e-12 &&
         std::abs(o.raw_base_stick[2] + 0.4) < 1e-12);

  // Release right grip -> right arm holds, base stops immediately, left arm stays authorized!
  b.right_grip = 0.0;
  o = step(b, true, true);
  assert(!o.drive_base_manual && !o.both_grips_authorized);
  assert(o.arm_authorized[0] && !o.arm_authorized[1]);

  // 04 Fold-arm toggle & 03 Work base linkage toggle are both rejected in Move mode.
  b.right_grip = 1.0; b.left_y = 0.0; b.left_x = 0.0; b.right_x = 0.0;
  step(b, true, true);
  b.y_pressed = true; step(b, true, true);
  b.y_pressed = false; o = step(b, true, true, false, true, false, 100);
  assert(!o.fold_arm_enabled);
  assert(o.haptics.size() == 1 && o.haptics[0].pattern == HapticPattern::kStrongShort2 &&
         o.haptics[0].reason == "fold_rejected");
  b.x_pressed = true; step(b, true, true, false, true, false, 600);
  b.x_pressed = false; o = step(b, true, true, false, true, false, 60);
  assert(!o.work_base_linkage_enabled);
  assert(o.haptics.size() == 1 && o.haptics[0].pattern == HapticPattern::kStrongShort2 &&
         o.haptics[0].reason == "base_linkage_rejected");

  // Switch Move -> Work via B click (short 2 pulses on both hands); rejected while base_moving=true!
  b.b_pressed = true; step(b, true, true, false, true, true, 600);
  b.b_pressed = false; o = step(b, true, true, false, true, true, 50);
  assert(o.mode == OperationMode::kMove && !o.mode_changed);
  assert(o.haptics.size() == 1 && o.haptics[0].reason == "mode_rejected");

  b.b_pressed = true; step(b, true, true, false, true, false, 600);
  b.b_pressed = false; o = step(b, true, true, false, true, false, 50);
  assert(o.mode == OperationMode::kWork && o.mode_changed);
  assert(o.haptics.size() == 1 && o.haptics[0].pattern == HapticPattern::kShort2 &&
         o.haptics[0].reason == "mode_work");

  // 04 Priority rule: under both_grips + right_trigger=1.0 (grasping an object), Y click toggles
  // fold-arm ONCE (must NOT double-toggle via legacy PICO Y + right_trigger!).
  b.right_trigger = 1.0;
  b.y_pressed = true; o = step(b, true, true, false, true, false, 40);
  assert(!o.fold_arm_enabled && o.haptics.empty());  // does NOT fire on press via legacy compat!
  b.y_pressed = false; o = step(b, true, true, false, true, false, 80);
  assert(o.fold_arm_enabled && o.torso_live_enabled);
  assert(o.haptics.size() == 1 && o.haptics[0].hand == HapticHand::kLeft &&
         o.haptics[0].pattern == HapticPattern::kShort2 && o.haptics[0].reason == "fold_enabled");
  b.right_trigger = 0.0;

  // 04 Work-mode right stick vertical lift + Mapper height rebase (zero snap-back!).
  b.right_y = 1.0;
  o = step(b, true, true);
  assert(std::abs(o.manual_lift_vz - 0.14) < 1e-12);
  {
    Parameters mp;
    Mapper m(mp);
    Anchor anc;
    anc.torso = {0.10, 1.00, 0.0, 0.0};
    Sample h0;
    h0.p = {0.0, 0.0, 1.60};
    m.engage(h0, anc);
    // Lift upward for 1.0 s at +0.14 m/s -> torso Z reaches 1.14 m.
    Feature t_lifted = anc.torso;
    for (int k = 0; k < 50; ++k) {
      t_lifted = m.mapTorso(h0, false, 0.0, 0.14, 0.02).first;
    }
    assert(std::abs(t_lifted[1] - 1.14) < 1e-9);
    // Stick returns to center (manual_lift_vz = 0.0): must NOT snap back to 1.00 m!
    const Feature t_neutral = m.mapTorso(h0, false, 0.0, 0.0, 0.02).first;
    assert(std::abs(t_neutral[1] - 1.14) < 1e-9);
    // Subsequent HMD squat (-0.10 m) follows cleanly from the NEW 1.14 m height baseline!
    Sample h_squat = h0;
    h_squat.p.z() -= 0.10;
    const Feature t_squat = m.mapTorso(h_squat, false, 0.0, 0.0, 0.02).first;
    assert(std::abs(t_squat[1] - (1.14 - mp.gain[1] * 0.10)) < 1e-9);
  }
  b.right_y = 0.0;

  // Legacy PICO compat Y + right_trigger still works when !both_grips.
  b.left_grip = 0.0; b.right_grip = 0.0;
  step(b, true, true);
  b.right_trigger = 1.0; b.y_pressed = true;
  o = step(b, true, true);
  assert(!o.fold_arm_enabled);  // toggled back to locked!
  assert(o.haptics.size() == 1 && o.haptics[0].hand == HapticHand::kLeft &&
         o.haptics[0].pattern == HapticPattern::kShort1 && o.haptics[0].reason == "fold_locked");
  b.right_trigger = 0.0; b.y_pressed = false;
  b.left_grip = 1.0; b.right_grip = 1.0;
  step(b, true, true);

  // 05 Pure capacitive Y+A touch chord (+1 next gesture) and Y+B touch chord (-1 prev gesture)
  // are strictly isolated from physical Y click and B mode switch!
  b.y_touched = true; b.a_touched = true; b.y_pressed = false;
  o = step(b, true, true, false, true, false, 20);
  assert(o.gesture_step_request == 0);
  o = step(b, true, true, false, true, false, 260);
  assert(o.gesture_step_request == 1);
  // Release pure capacitive Y+A -> must NOT trigger Y fold-arm toggle!
  b.y_touched = false; b.a_touched = false;
  o = step(b, true, true, false, true, false, 40);
  assert(!o.fold_arm_enabled && o.haptics.empty());

  // Y+B touch even if B is pressed -> emits -1 and must NOT switch mode to Move!
  b.y_touched = true; b.b_touched = true; b.b_pressed = true;
  step(b, true, true, false, true, false, 20);
  o = step(b, true, true, false, true, false, 260);
  assert(o.gesture_step_request == -1);
  b.y_touched = false; b.b_touched = false; b.b_pressed = false;
  o = step(b, true, true, false, true, false, 40);
  assert(o.mode == OperationMode::kWork && !o.mode_changed);

  // 06 X + Y soft stop (highest priority -> long fault pulse on both hands).
  b.x_pressed = true; b.y_pressed = true;
  o = step(b, true, true);
  assert(o.soft_stop_triggered);
  assert(o.haptics.size() == 1 && o.haptics[0].hand == HapticHand::kBoth &&
         o.haptics[0].pattern == HapticPattern::kLong1 && o.haptics[0].priority == 2 &&
         o.haptics[0].reason == "soft_stop");

  // Default (hold_on_stream_loss=false): HMD/controller tracking loss & comm gaps NEVER latch CONTROL_HOLD!
  b.x_pressed = false; b.y_pressed = false;
  o = step(b, true, true, false, false, false, 20);  // HMD tracking lost while active
  assert(!o.fault_hold_triggered && o.haptics.empty());
  t_ns += 20'000'000LL;
  o = km.step(b, t_ns, true, true, true, true, false, false, true);  // comm gap + single controller FOV drop
  assert(!o.fault_hold_triggered && o.haptics.empty() && o.arm_authorized[0] && o.arm_authorized[1]);

  // Opt-in strict mode (hold_on_stream_loss=true) still emits tracking_loss / comm_fault holds & haptics.
  {
    DualModeConfig strict_cfg = cfg;
    strict_cfg.hold_on_stream_loss = true;
    DualModeKeymap km_strict(strict_cfg);
    auto os = km_strict.step(b, t_ns += 20'000'000LL, true, true, false, false, false);
    assert(os.fault_hold_triggered);
    assert(os.haptics.size() == 1 && os.haptics[0].pattern == HapticPattern::kLong1 &&
           os.haptics[0].reason == "tracking_loss");
    km_strict.step(b, t_ns += 20'000'000LL, true, true, false, true, false);
    os = km_strict.step(b, t_ns += 20'000'000LL, true, true, true, true, false, true, true);
    assert(os.fault_hold_triggered);
    assert(os.haptics.size() == 1 && os.haptics[0].hand == HapticHand::kBoth &&
           os.haptics[0].pattern == HapticPattern::kLong1 && os.haptics[0].reason == "comm_fault");
  }

  // Startup waist follow (default_fold_arm_enabled=true) + single-grip waist follow + 1.0s Y press toggle.
  {
    DualModeConfig cfg2 = cfg;
    cfg2.default_fold_arm_enabled = true;
    cfg2.torso_single_grip_allowed = true;
    DualModeKeymap km2(cfg2);
    DualModeButtons b2;
    b2.left_grip = 1.0; b2.right_grip = 1.0; b2.x_pressed = true; b2.a_pressed = true;
    auto o2 = km2.step(b2, t_ns += 20'000'000LL, false, false, false, true, false);
    assert(o2.engage_requested);
    km2.resetForNewSession();
    assert(km2.foldArmEnabled());
    b2.x_pressed = false; b2.a_pressed = false;
    o2 = km2.step(b2, t_ns += 20'000'000LL, true, true, false, true, false);
    assert(o2.fold_arm_enabled && o2.torso_live_enabled);
    // Single grip keeps waist live when torso_single_grip_allowed=true!
    b2.left_grip = 0.0;
    o2 = km2.step(b2, t_ns += 20'000'000LL, true, true, false, true, false);
    assert(o2.torso_live_enabled && !o2.arm_authorized[0] && o2.arm_authorized[1]);
    // 1.0s Y hold under both grips toggles waist cleanly (no 0.45s silent drop!).
    b2.left_grip = 1.0; b2.y_pressed = true;
    km2.step(b2, t_ns += 20'000'000LL, true, true, false, true, false);
    b2.y_pressed = false;
    o2 = km2.step(b2, t_ns += 1'000'000'000LL, true, true, false, true, false);
    assert(!o2.fold_arm_enabled && !o2.torso_live_enabled);
    // Quick Y click (< gesture_touch_dwell_s) while right thumb rests capacitively on A (a_touched=true)
    // MUST still unlock waist cleanly instead of being silently swallowed!
    b2.a_touched = true; b2.y_touched = true; b2.y_pressed = true;
    o2 = km2.step(b2, t_ns += 20'000'000LL, true, true, false, true, false);
    assert(o2.gesture_step_request == 0);
    b2.y_pressed = false; b2.y_touched = false;
    o2 = km2.step(b2, t_ns += 120'000'000LL, true, true, false, true, false);
    assert(o2.gesture_step_request == 0 && o2.fold_arm_enabled && o2.torso_live_enabled);
    assert(o2.haptics.size() == 1 && o2.haptics[0].reason == "fold_enabled");
  }

  // Separated Incremental Mode (TeleopMode::kIncremental):
  //   - Rising edge of Side Grip from released starts directly (engage_requested=true).
  //   - X + A triggers smooth joint-space reset (reset_requested=true) without starting tracking.
  //   - After X + A reset (or fault hold while Grip is held), releasing and re-squeezing Grip directly re-engages.
  {
    DualModeConfig cfg_inc = cfg;
    cfg_inc.teleop_mode = TeleopMode::kIncremental;
    DualModeKeymap km_inc(cfg_inc);
    DualModeButtons bi;

    // X + A while inactive requests joint-space reset only (never engage_requested).
    bi.x_pressed = true; bi.a_pressed = true;
    auto oi = km_inc.step(bi, t_ns += 20'000'000LL, false, false, false, true, false);
    assert(!oi.engage_requested && oi.reset_requested);
    bi.x_pressed = false; bi.a_pressed = false;
    km_inc.step(bi, t_ns += 20'000'000LL, false, false, false, true, false);

    // Squeezing Left Side Grip directly engages session and authorizes left arm immediately!
    bi.left_grip = 1.0;
    oi = km_inc.step(bi, t_ns += 20'000'000LL, false, false, false, true, false);
    assert(oi.engage_requested && !oi.reset_requested);
    assert(oi.arm_authorized[0] && !oi.arm_authorized[1]);
    km_inc.resetForNewSession();

    // X + A while active triggers reset_requested (smooth return to startup pose) without engage_requested!
    bi.x_pressed = true; bi.a_pressed = true;
    oi = km_inc.step(bi, t_ns += 20'000'000LL, true, true, false, true, false);
    assert(!oi.engage_requested && oi.reset_requested);
    km_inc.resetForNewSession();
    bi.x_pressed = false; bi.a_pressed = false;

    // After reset drops active=false while left_grip is still held:
    // holding grip continuously must NOT cancel reset / auto-re-engage until released and re-squeezed.
    oi = km_inc.step(bi, t_ns += 20'000'000LL, false, true, false, true, false);
    assert(!oi.engage_requested && !oi.reset_requested);
    bi.left_grip = 0.0;
    oi = km_inc.step(bi, t_ns += 20'000'000LL, false, true, false, true, false);
    assert(!oi.engage_requested);
    bi.right_grip = 1.0;
    oi = km_inc.step(bi, t_ns += 20'000'000LL, false, true, false, true, false);
    assert(oi.engage_requested && !oi.arm_authorized[0] && oi.arm_authorized[1]);
  }

  // Physical Y press (1.27s and 2.16s, even after 400ms Y+A capacitive touch pre-dwell!)
  // MUST ALWAYS toggle waist cleanly (reproducing 2026-12-10-01-32-52_0.bag); 4.0s emits fold_hold_too_long;
  // bare Y without grips emits fold_need_both_grips.
  {
    DualModeConfig cfg_y = cfg;
    cfg_y.pico_compat_y_trigger_toggle = false;
    DualModeKeymap km_y(cfg_y);
    int64_t ty = 200'000'000'000LL;
    DualModeButtons by;
    by.left_grip = 1.0; by.right_grip = 1.0; by.a_touched = true;
    // 1.27s physical Y press while right thumb rests on A -> MUST unlock waist, gesture=0!
    by.y_touched = true; by.y_pressed = true;
    auto oy = km_y.step(by, ty += 20'000'000LL, true, true, false, true, false);
    assert(oy.gesture_step_request == 0);
    oy = km_y.step(by, ty += 1'250'000'000LL, true, true, false, true, false);
    assert(oy.gesture_step_request == 0);
    by.y_pressed = false;
    oy = km_y.step(by, ty += 20'000'000LL, true, true, false, true, false);
    assert(oy.fold_arm_enabled && oy.torso_live_enabled);
    assert(oy.haptics.size() == 1 && oy.haptics[0].reason == "fold_enabled");
    // 400ms capacitive Y+A pre-touch (triggers gesture_req=+1), THEN 2.16s physical Y press -> MUST lock waist!
    by.y_touched = true; by.y_pressed = false;
    km_y.step(by, ty += 20'000'000LL, true, true, false, true, false);
    oy = km_y.step(by, ty += 380'000'000LL, true, true, false, true, false);
    assert(oy.gesture_step_request == 1);
    by.y_pressed = true;
    km_y.step(by, ty += 20'000'000LL, true, true, false, true, false);
    by.y_pressed = false;
    oy = km_y.step(by, ty += 2'160'000'000LL, true, true, false, true, false);
    assert(!oy.fold_arm_enabled);
    assert(oy.haptics.size() == 1 && oy.haptics[0].reason == "fold_locked");
    // 4.0s Y hold emits fold_hold_too_long
    by.y_touched = false;
    km_y.step(by, ty += 600'000'000LL, true, true, false, true, false);
    by.y_pressed = true;
    km_y.step(by, ty += 20'000'000LL, true, true, false, true, false);
    by.y_pressed = false;
    oy = km_y.step(by, ty += 4'000'000'000LL, true, true, false, true, false);
    assert(!oy.fold_arm_enabled);
    assert(oy.haptics.size() == 1 && oy.haptics[0].reason == "fold_hold_too_long");
    // Bare Y without grips emits fold_need_both_grips
    by.left_grip = 0.0; by.right_grip = 0.0;
    km_y.step(by, ty += 600'000'000LL, true, true, false, true, false);
    by.y_pressed = true;
    km_y.step(by, ty += 20'000'000LL, true, true, false, true, false);
    by.y_pressed = false;
    oy = km_y.step(by, ty += 120'000'000LL, true, true, false, true, false);
    assert(!oy.fold_arm_enabled);
    assert(oy.haptics.size() == 1 && oy.haptics[0].reason == "fold_need_both_grips");
  }

  std::cout << "rigid_dual_mode_keymap_test PASS (absolute X+A start/reset + incremental Grip start & X+A reset + 01-06 + haptics)\n";
  // 2.2s Both Grips + X toggles cleanly (<= 3.5s); 4.0s emits hold_too_long; bare X without grips emits need_both_grips.
  {
    DualModeConfig cfg_x = cfg;
    cfg_x.enable_reachability_base = true;
    DualModeKeymap km_x(cfg_x);
    int64_t tx = 100'000'000'000LL;
    DualModeButtons bx;
    bx.left_grip = 1.0; bx.right_grip = 1.0;
    km_x.step(bx, tx += 20'000'000LL, true, true, false, true, false);
    bx.x_pressed = true;
    km_x.step(bx, tx += 20'000'000LL, true, true, false, true, false);
    bx.x_pressed = false;
    auto ox = km_x.step(bx, tx += 2'200'000'000LL, true, true, false, true, false);
    assert(ox.work_base_linkage_enabled);
    assert(ox.haptics.size() == 1 && ox.haptics[0].reason == "base_linkage_on");
    // Over-held 4.0s press -> explicit rejection haptic, state unchanged
    bx.x_pressed = true;
    km_x.step(bx, tx += 600'000'000LL, true, true, false, true, false);
    bx.x_pressed = false;
    ox = km_x.step(bx, tx += 4'000'000'000LL, true, true, false, true, false);
    assert(ox.work_base_linkage_enabled);
    assert(ox.haptics.size() == 1 && ox.haptics[0].reason == "base_linkage_hold_too_long");
    // Bare X without grips -> explicit need_both_grips haptic, state unchanged
    bx.left_grip = 0.0; bx.right_grip = 0.0;
    km_x.step(bx, tx += 600'000'000LL, true, true, false, true, false);
    bx.x_pressed = true;
    km_x.step(bx, tx += 20'000'000LL, true, true, false, true, false);
    bx.x_pressed = false;
    ox = km_x.step(bx, tx += 200'000'000LL, true, true, false, true, false);
    assert(ox.work_base_linkage_enabled);
    assert(ox.haptics.size() == 1 && ox.haptics[0].reason == "base_linkage_need_both_grips");
  }

  // Problem 2B regression: (1) brief HMD flicker during X+A hold must NOT swallow rising edge,
  // and (2) 60 ms two-hand skew between X and A while inactive engages cleanly without false single-key triggers.
  {
    DualModeConfig cfg_p2 = cfg;
    cfg_p2.teleop_mode = TeleopMode::kAbsolute;
    DualModeKeymap km2(cfg_p2);
    int64_t t2 = 200'000'000'000LL;
    DualModeButtons b2;
    // Press X+A while HMD momentarily invalid -> emits reject haptic, does NOT consume chord!
    b2.x_pressed = true; b2.a_pressed = true;
    auto o2 = km2.step(b2, t2 += 20'000'000LL, false, true, false, /*hmd_valid=*/false, false);
    assert(!o2.engage_requested);
    assert(o2.haptics.size() == 1 && o2.haptics[0].reason == "prepare_rejected");
    // Next frame HMD recovers while X+A still held -> engages immediately!
    o2 = km2.step(b2, t2 += 20'000'000LL, false, true, false, /*hmd_valid=*/true, false);
    assert(o2.engage_requested);
    km2.resetForNewSession();
    b2.x_pressed = false; b2.a_pressed = false;
    km2.step(b2, t2 += 20'000'000LL, false, true, false, true, false);
    // 60 ms staggered X then A when inactive -> engages cleanly; 180 ms staggered -> ignored.
    b2.x_pressed = true;
    o2 = km2.step(b2, t2 += 20'000'000LL, false, true, false, true, false);
    assert(!o2.engage_requested);
    b2.x_pressed = false;
    km2.step(b2, t2 += 20'000'000LL, false, true, false, true, false);
    b2.a_pressed = true;
    o2 = km2.step(b2, t2 += 40'000'000LL, false, true, false, true, false);
    assert(o2.engage_requested);
    km2.resetForNewSession();
    b2.a_pressed = false;
    km2.step(b2, t2 += 20'000'000LL, false, true, false, true, false);
    b2.x_pressed = true;
    km2.step(b2, t2 += 20'000'000LL, false, true, false, true, false);
    b2.x_pressed = false;
    km2.step(b2, t2 += 180'000'000LL, false, true, false, true, false);
    b2.a_pressed = true;
    o2 = km2.step(b2, t2 += 20'000'000LL, false, true, false, true, false);
    assert(!o2.engage_requested);
    std::cout << "Problem 2B X+A flicker resilience & 130ms chord-skew grace OK\n";
  }

  // Issue 3 Alpha regression:
  // (1) Active-state X+A reset supports 110ms two-hand skew when grips released (never during grip hold);
  // (2) Transient base_moving does NOT latch prepare_consumed_ (holding X+A succeeds immediately when base stops);
  // (3) Chest-mount asymmetric-FOV single-hand 0.45s hold fallback unlocks (!active) AND resets (active) cleanly
  //     without false-triggering when both hands are visible or when grips are held, and suppresses misleading
  //     base_linkage_need_both_grips haptics while right hand is out of FOV.
  {
    DualModeConfig cfg3 = cfg;
    cfg3.teleop_mode = TeleopMode::kAbsolute;
    cfg3.enable_reachability_base = true;
    DualModeKeymap km3(cfg3);
    int64_t t3 = 300'000'000'000LL;
    DualModeButtons b3;

    // 1) Transient base_moving while holding X+A -> rejects first, then engages immediately once base stops!
    b3.x_pressed = true; b3.a_pressed = true;
    auto o3 = km3.step(b3, t3 += 20'000'000LL, /*active=*/false, true, false, true, /*base_moving=*/true);
    assert(!o3.engage_requested);
    assert(o3.haptics.size() == 1 && o3.haptics[0].reason == "prepare_rejected");
    o3 = km3.step(b3, t3 += 40'000'000LL, /*active=*/false, true, false, true, /*base_moving=*/false);
    assert(o3.engage_requested);
    km3.resetForNewSession();
    b3.x_pressed = false; b3.a_pressed = false;
    km3.step(b3, t3 += 20'000'000LL, /*active=*/true, true, false, true, false);

    // 2) Active-state 110 ms staggered X -> A reset with grips released -> resets cleanly!
    b3.x_pressed = true;
    o3 = km3.step(b3, t3 += 20'000'000LL, /*active=*/true, true, false, true, false);
    assert(!o3.reset_requested);
    b3.x_pressed = false;
    km3.step(b3, t3 += 50'000'000LL, /*active=*/true, true, false, true, false);
    b3.a_pressed = true;
    o3 = km3.step(b3, t3 += 60'000'000LL, /*active=*/true, true, false, true, false);
    assert(o3.reset_requested);
    km3.resetForNewSession();
    b3.a_pressed = false;
    km3.step(b3, t3 += 20'000'000LL, /*active=*/false, true, false, true, false);

    // 3) Asymmetric-FOV unlock: right hand out of Quest FOV (right_pose_valid=false), hold X for 0.18s -> engages!
    //    Short 0.10s glitch/tap must NOT trigger yet.
    b3.x_pressed = true;
    o3 = km3.step(b3, t3 += 20'000'000LL, /*active=*/false, true, false, true, false, true, false, true, false);
    assert(!o3.engage_requested);
    o3 = km3.step(b3, t3 += 100'000'000LL, /*active=*/false, true, false, true, false, true, false, true, false);
    assert(!o3.engage_requested);
    o3 = km3.step(b3, t3 += 90'000'000LL, /*active=*/false, true, false, true, false, true, false, true, false);
    assert(o3.engage_requested);
    km3.resetForNewSession();
    // Keep holding X across the transition to active -> MUST NOT double-fire reset!
    o3 = km3.step(b3, t3 += 500'000'000LL, /*active=*/true, true, false, true, false, true, false, true, false);
    assert(!o3.reset_requested);
    b3.x_pressed = false;
    km3.step(b3, t3 += 20'000'000LL, /*active=*/true, true, false, true, false, true, false, true, false);

    // 4) Asymmetric-FOV reset while active: brief 0.08s X tap while right hand is out of FOV must NOT emit
    //    misleading base_linkage_need_both_grips; holding A for 0.20s (matching real-bag 215ms press) resets cleanly!
    b3.x_pressed = true;
    o3 = km3.step(b3, t3 += 20'000'000LL, /*active=*/true, true, false, true, false, true, false, true, false);
    assert(!o3.reset_requested);
    b3.x_pressed = false;
    o3 = km3.step(b3, t3 += 80'000'000LL, /*active=*/true, true, false, true, false, true, false, true, false);
    assert(!o3.reset_requested && o3.haptics.empty());
    // Now hold A for 0.20s while left hand is out of FOV (well past 130ms X->A skew window) -> resets cleanly!
    b3.a_pressed = true;
    km3.step(b3, t3 += 300'000'000LL, /*active=*/true, true, false, true, false, true, false, false, true);
    o3 = km3.step(b3, t3 += 200'000'000LL, /*active=*/true, true, false, true, false, true, false, false, true);
    assert(o3.reset_requested);
    km3.resetForNewSession();
    b3.a_pressed = false;
    km3.step(b3, t3 += 20'000'000LL, /*active=*/true, true, false, true, false, true, false, true, true);

    // 5) Guard: holding X for 1.0s when BOTH controllers are valid must NEVER false-trigger reset!
    b3.x_pressed = true;
    km3.step(b3, t3 += 20'000'000LL, /*active=*/true, true, false, true, false, true, false, true, true);
    o3 = km3.step(b3, t3 += 1'000'000'000LL, /*active=*/true, true, false, true, false, true, false, true, true);
    assert(!o3.reset_requested);
    // Guard: holding X for 1.0s with BOTH grips held while right hand lost must NEVER false-trigger reset
    // (protects Both-Grips+X work-mode base-linkage click!).
    b3.left_grip = 1.0; b3.right_grip = 1.0;
    km3.step(b3, t3 += 20'000'000LL, /*active=*/true, true, false, true, false, true, false, true, false);
    o3 = km3.step(b3, t3 += 1'000'000'000LL, /*active=*/true, true, false, true, false, true, false, true, false);
    assert(!o3.reset_requested);
    b3.x_pressed = false;
    km3.step(b3, t3 += 300'000'000LL, /*active=*/true, true, false, true, false, true, false, true, true);

    // 6) Real-bag 1217ik (3:01 & 3:20) natural-grip X+A regressions:
    //    - Active with BOTH grips held + left hand out of chest FOV: holding A for 0.20s resets cleanly!
    b3.a_pressed = true;
    km3.step(b3, t3 += 20'000'000LL, /*active=*/true, true, false, true, false, true, false, false, true);
    o3 = km3.step(b3, t3 += 200'000'000LL, /*active=*/true, true, false, true, false, true, false, false, true);
    assert(o3.reset_requested);
    km3.resetForNewSession();
    b3.a_pressed = false;
    km3.step(b3, t3 += 20'000'000LL, /*active=*/false, true, false, true, false, true, false, false, true);

    //    - Inactive with right grip naturally held (0.00, 1.00) + left hand out of chest FOV: holding A 0.20s engages!
    b3.left_grip = 0.0; b3.right_grip = 1.0;
    km3.step(b3, t3 += 20'000'000LL, /*active=*/false, true, false, true, false, true, false, false, true);
    b3.a_pressed = true;
    km3.step(b3, t3 += 20'000'000LL, /*active=*/false, true, false, true, false, true, false, false, true);
    o3 = km3.step(b3, t3 += 200'000'000LL, /*active=*/false, true, false, true, false, true, false, false, true);
    assert(o3.engage_requested);
    km3.resetForNewSession();
    b3.a_pressed = false;
    b3.left_grip = 1.0; b3.right_grip = 1.0;
    km3.step(b3, t3 += 20'000'000LL, /*active=*/true, true, false, true, false, true, false, true, true);

    //    - Active with BOTH grips held: staggered X -> A overlap AND disjoint A -> X 120 ms skew
    //      both reset cleanly WITHOUT firing base_linkage toggle!
    b3.x_pressed = true;
    o3 = km3.step(b3, t3 += 20'000'000LL, /*active=*/true, true, false, true, false);
    assert(!o3.reset_requested && o3.haptics.empty());
    b3.a_pressed = true;
    o3 = km3.step(b3, t3 += 80'000'000LL, /*active=*/true, true, false, true, false);
    assert(o3.reset_requested && o3.haptics.empty());
    b3.x_pressed = false;
    o3 = km3.step(b3, t3 += 40'000'000LL, /*active=*/false, true, false, true, false);
    assert(o3.haptics.empty());
    b3.a_pressed = false;
    km3.resetForNewSession();
    km3.step(b3, t3 += 300'000'000LL, /*active=*/true, true, false, true, false);
    b3.a_pressed = true;
    o3 = km3.step(b3, t3 += 20'000'000LL, /*active=*/true, true, false, true, false);
    assert(!o3.reset_requested && o3.haptics.empty());
    b3.a_pressed = false;
    o3 = km3.step(b3, t3 += 60'000'000LL, /*active=*/true, true, false, true, false);
    assert(o3.haptics.empty());
    b3.x_pressed = true;
    o3 = km3.step(b3, t3 += 60'000'000LL, /*active=*/true, true, false, true, false);
    assert(o3.reset_requested && o3.haptics.empty());

    std::cout << "Issue 3 Alpha X+A active-skew + base_moving hold-through + chest-FOV 0.18s fallback OK\n";
  }

  // Quest UDP 15170 Voice Prompt Protocol coverage (103~108, 201~205, 301, 304~306, 308 + 3s throttle):
  {
    DualModeConfig cfg_v = cfg;
    cfg_v.enable_reachability_base = true;
    cfg_v.pico_compat_y_trigger_toggle = false;
    DualModeKeymap km_v(cfg_v);
    int64_t tv = 500'000'000'000LL;
    DualModeButtons bv;

    // 201: X+A with invalid HMD -> calibration_failed (201)
    bv.x_pressed = true; bv.a_pressed = true;
    auto ov = km_v.step(bv, tv += 20'000'000LL, false, false, false, /*hmd=*/false, false);
    assert(ov.haptics.size() == 1 && ov.haptics[0].voice_code == kVoiceCalibrationFailed &&
           ov.haptics[0].priority == 1 && !ov.haptics[0].voice_interrupt);

    // 202: X+A unlock with valid HMD while base_moving -> unlock_failed (202)
    ov = km_v.step(bv, tv += 600'000'000LL, false, false, false, /*hmd=*/true, /*base_moving=*/true);
    assert(ov.haptics.size() == 1 && ov.haptics[0].voice_code == kVoiceUnlockFailed &&
           ov.haptics[0].priority == 1 && !ov.haptics[0].voice_interrupt);

    // Engage cleanly
    ov = km_v.step(bv, tv += 20'000'000LL, false, false, false, true, false);
    assert(ov.engage_requested);
    km_v.resetForNewSession();
    bv.x_pressed = false; bv.a_pressed = false;
    bv.left_grip = 1.0; bv.right_grip = 1.0;
    km_v.step(bv, tv += 20'000'000LL, true, true, false, true, false);

    // 203: Work mode + both_grips + X while base_moving -> REJECT toggle and emit 203!
    bv.x_pressed = true;
    km_v.step(bv, tv += 600'000'000LL, true, true, false, true, /*base_moving=*/true);
    bv.x_pressed = false;
    ov = km_v.step(bv, tv += 60'000'000LL, true, true, false, true, /*base_moving=*/true);
    assert(!ov.work_base_linkage_enabled);
    assert(ov.haptics.size() == 1 && ov.haptics[0].reason == "base_linkage_base_moving" &&
           ov.haptics[0].voice_code == kVoiceBaseNotStopped && ov.haptics[0].priority == 1);

    // 105 / 106: Base stopped -> both_grips + X toggles ON (105) then OFF (106)
    bv.x_pressed = true; km_v.step(bv, tv += 600'000'000LL, true, true, false, true, false);
    bv.x_pressed = false; ov = km_v.step(bv, tv += 60'000'000LL, true, true, false, true, false);
    assert(ov.work_base_linkage_enabled && ov.haptics.size() == 1 && ov.haptics[0].voice_code == kVoiceBaseLinkageOn);
    bv.x_pressed = true; km_v.step(bv, tv += 60'000'000LL, true, true, false, true, false);
    bv.x_pressed = false; ov = km_v.step(bv, tv += 60'000'000LL, true, true, false, true, false);
    assert(!ov.work_base_linkage_enabled && ov.haptics.size() == 1 && ov.haptics[0].voice_code == kVoiceBaseLinkageOff);

    // 107 / 108: Work mode + both_grips + Y -> 107 (ON) then 108 (LOCKED)
    bv.y_pressed = true; km_v.step(bv, tv += 60'000'000LL, true, true, false, true, false);
    bv.y_pressed = false; ov = km_v.step(bv, tv += 60'000'000LL, true, true, false, true, false);
    assert(ov.fold_arm_enabled && ov.haptics.size() == 1 && ov.haptics[0].voice_code == kVoiceFoldArmOn);
    bv.y_pressed = true; km_v.step(bv, tv += 60'000'000LL, true, true, false, true, false);
    bv.y_pressed = false; ov = km_v.step(bv, tv += 60'000'000LL, true, true, false, true, false);
    assert(!ov.fold_arm_enabled && ov.haptics.size() == 1 && ov.haptics[0].voice_code == kVoiceFoldArmLocked);

    // 205: Work mode without grips: X click, Y click, and per-side index trigger rising edge
    bv.left_grip = 0.0; bv.right_grip = 0.0;
    km_v.step(bv, tv += 600'000'000LL, true, true, false, true, false);
    bv.x_pressed = true; km_v.step(bv, tv += 20'000'000LL, true, true, false, true, false);
    bv.x_pressed = false; ov = km_v.step(bv, tv += 60'000'000LL, true, true, false, true, false);
    assert(ov.haptics.size() == 1 && ov.haptics[0].voice_code == kVoiceNeedSideGrip);
    bv.left_trigger = 0.9;
    ov = km_v.step(bv, tv += 20'000'000LL, true, true, false, true, false);
    assert(ov.haptics.size() == 1 && ov.haptics[0].pattern == HapticPattern::kNone &&
           ov.haptics[0].voice_code == kVoiceNeedSideGrip && ov.haptics[0].reason == "left_grip_required");
    // Schmitt hysteresis: oscillating around 0.65 (0.55 -> 0.70) without releasing <= 0.35 MUST NOT re-fire 205!
    bv.left_trigger = 0.55;
    ov = km_v.step(bv, tv += 20'000'000LL, true, true, false, true, false);
    assert(ov.haptics.empty());
    bv.left_trigger = 0.70;
    ov = km_v.step(bv, tv += 20'000'000LL, true, true, false, true, false);
    assert(ov.haptics.empty());
    // Release below 0.35 re-arms rising edge cleanly
    bv.left_trigger = 0.0;
    km_v.step(bv, tv += 20'000'000LL, true, true, false, true, false);

    // 103 -> Move mode; 205 on drive stick without both grips; 204 on X/Y toggle in Move mode; 104 back to Work
    bv.b_pressed = true; km_v.step(bv, tv += 600'000'000LL, true, true, false, true, false);
    bv.b_pressed = false; ov = km_v.step(bv, tv += 60'000'000LL, true, true, false, true, false);
    assert(ov.mode == OperationMode::kMove && ov.haptics.size() == 1 && ov.haptics[0].voice_code == kVoiceModeMove);
    bv.left_y = 0.85;
    ov = km_v.step(bv, tv += 20'000'000LL, true, true, false, true, false);
    assert(ov.haptics.size() == 1 && ov.haptics[0].pattern == HapticPattern::kNone &&
           ov.haptics[0].voice_code == kVoiceNeedSideGrip && ov.haptics[0].reason == "base_drive_need_both_grips");
    bv.left_y = 0.0; bv.left_grip = 1.0; bv.right_grip = 1.0;
    km_v.step(bv, tv += 600'000'000LL, true, true, false, true, false);
    bv.x_pressed = true; km_v.step(bv, tv += 20'000'000LL, true, true, false, true, false);
    bv.x_pressed = false; ov = km_v.step(bv, tv += 60'000'000LL, true, true, false, true, false);
    assert(ov.haptics.size() == 1 && ov.haptics[0].voice_code == kVoiceNeedWorkMode);
    bv.y_pressed = true; km_v.step(bv, tv += 600'000'000LL, true, true, false, true, false);
    bv.y_pressed = false; ov = km_v.step(bv, tv += 60'000'000LL, true, true, false, true, false);
    assert(ov.haptics.size() == 1 && ov.haptics[0].voice_code == kVoiceNeedWorkMode);
    // B click rejected when base_moving -> 203
    bv.b_pressed = true; km_v.step(bv, tv += 600'000'000LL, true, true, false, true, /*base_moving=*/true);
    bv.b_pressed = false; ov = km_v.step(bv, tv += 60'000'000LL, true, true, false, true, /*base_moving=*/true);
    assert(ov.haptics.size() == 1 && ov.haptics[0].voice_code == kVoiceBaseNotStopped);
    // B click base stopped -> 104
    bv.b_pressed = true; km_v.step(bv, tv += 600'000'000LL, true, true, false, true, false);
    bv.b_pressed = false; ov = km_v.step(bv, tv += 60'000'000LL, true, true, false, true, false);
    assert(ov.mode == OperationMode::kWork && ov.haptics.size() == 1 && ov.haptics[0].voice_code == kVoiceModeWork);

    // 301: Soft stop X + Y -> priority=2, interrupt=true
    bv.x_pressed = true; bv.y_pressed = true;
    ov = km_v.step(bv, tv += 20'000'000LL, true, true, false, true, false);
    assert(ov.soft_stop_triggered && ov.haptics.size() == 1 &&
           ov.haptics[0].voice_code == kVoiceSoftStop && ov.haptics[0].priority == 2 &&
           ov.haptics[0].voice_interrupt);

    // VoiceRejectThrottle: 201~205 3s per-code debounce; 102~108 never throttled
    VoiceRejectThrottle throttle(3.0);
    assert(throttle.filter(kVoiceNeedWorkMode, 1'000'000'000LL) == kVoiceNeedWorkMode);
    assert(throttle.filter(kVoiceNeedWorkMode, 2'500'000'000LL) == kVoiceNone);        // same code < 3s suppressed
    assert(throttle.filter(kVoiceNeedSideGrip, 2'500'000'000LL) == kVoiceNeedSideGrip); // different code allowed
    assert(throttle.filter(kVoiceNeedWorkMode, 4'100'000'000LL) == kVoiceNeedWorkMode); // >= 3s allowed
    assert(throttle.filter(kVoiceModeMove, 4'100'000'000LL) == kVoiceModeMove);
    assert(throttle.filter(kVoiceModeMove, 4'200'000'000LL) == kVoiceModeMove);         // 103 never throttled

    // TrackingVoiceTracker: <0.35s glitch silent; >=0.35s emits 304/305/306; all 3 valid emits 308 once
    TrackingVoiceTracker tracker(0.35);
    std::vector<HapticSignal> tev;
    tracker.step({{true, true, true}}, 1'000'000'000LL, tev);
    assert(tev.empty());  // startup never emits 308
    tracker.step({{false, true, true}}, 1'100'000'000LL, tev);
    tracker.step({{false, true, true}}, 1'400'000'000LL, tev);  // 0.30s < 0.35s
    assert(tev.empty());
    tracker.step({{true, true, true}}, 1'420'000'000LL, tev);   // recovered before 0.35s -> no 304, no 308
    assert(tev.empty());
    // Now real >= 0.35s left loss, followed by right loss
    tracker.step({{false, true, true}}, 2'000'000'000LL, tev);
    tracker.step({{false, false, true}}, 2'360'000'000LL, tev);
    assert(tev.size() == 1 && tev[0].voice_code == kVoiceTrackingLostLeft &&
           tev[0].pattern == HapticPattern::kNone && tev[0].priority == 2 && tev[0].voice_interrupt);
    tev.clear();
    tracker.step({{true, false, true}}, 2'720'000'000LL, tev);  // left recovered, right hit 0.36s -> 305, NOT 308!
    assert(tev.size() == 1 && tev[0].voice_code == kVoiceTrackingLostRight && tev[0].voice_interrupt);
    tev.clear();
    tracker.step({{true, true, true}}, 2'800'000'000LL, tev);   // all 3 recovered -> 308 (interrupt=false)
    assert(tev.size() == 1 && tev[0].voice_code == kVoiceTrackingRecovered &&
           tev[0].pattern == HapticPattern::kNone && tev[0].priority == 2 && !tev[0].voice_interrupt);
    tev.clear();
    tracker.step({{true, true, true}}, 2'900'000'000LL, tev);   // does not repeat 308
    assert(tev.empty());
    // clearPendingLossStarts prevents false 306 across a comm gap
    tracker.step({{true, true, false}}, 3'000'000'000LL, tev);
    tracker.clearPendingLossStarts();
    tracker.step({{true, true, false}}, 4'000'000'000LL, tev);  // restarts timer at 4.0s
    assert(tev.empty());
    tracker.step({{true, true, false}}, 4'360'000'000LL, tev);  // 0.36s after restart -> 306
    assert(tev.size() == 1 && tev[0].voice_code == kVoiceTrackingLostHead && tev[0].voice_interrupt);
    std::cout << "Quest UDP 15170 Voice Prompt Protocol unit tests PASS (103~108, 201~205, 301, 304~306, 308)\n";
  }

  // Session-end resetOnSessionEnd() regression: must clear startup_chord_held_, xy_prev_, grip_held_, any_grip_prev_.
  {
    DualModeConfig cfg_se = cfg;
    DualModeKeymap km_se(cfg_se);
    int64_t tse = 600'000'000'000LL;
    DualModeButtons bse;
    // End old session while holding X+Y and both grips
    bse.x_pressed = true; bse.y_pressed = true;
    bse.left_grip = 0.9; bse.right_grip = 0.9;
    auto ose = km_se.step(bse, tse += 20'000'000LL, /*active=*/true, true, false, true, false);
    assert(ose.soft_stop_triggered);
    km_se.resetOnSessionEnd();

    // New session frame 1: X+Y MUST NOT be swallowed by stale xy_prev_!
    ose = km_se.step(bse, tse += 20'000'000LL, /*active=*/false, true, false, true, false);
    assert(ose.soft_stop_triggered);
    km_se.resetOnSessionEnd();

    // New session frame 1: half-grip 0.50 MUST NOT stay latched from old grip_held_!
    bse = DualModeButtons{};
    bse.left_grip = 0.50;
    ose = km_se.step(bse, tse += 20'000'000LL, /*active=*/false, true, false, true, false);
    assert(!ose.arm_authorized[0]);

    // New session frame 1: single-hand X -> A staggered 100 ms unlock MUST NOT be blocked by startup_chord_held_!
    km_se.resetOnSessionEnd();
    bse = DualModeButtons{};
    bse.x_pressed = true;
    ose = km_se.step(bse, tse += 20'000'000LL, /*active=*/false, true, false, true, false);
    assert(!ose.engage_requested);
    bse.x_pressed = false; bse.a_pressed = true;
    ose = km_se.step(bse, tse += 80'000'000LL, /*active=*/false, true, false, true, false);
    assert(ose.engage_requested);

    // Incremental mode: old session destroyed while holding grip -> new session frame 1 grip MUST engage!
    DualModeConfig cfg_inc = cfg;
    cfg_inc.teleop_mode = TeleopMode::kIncremental;
    DualModeKeymap km_inc(cfg_inc);
    bse = DualModeButtons{};
    bse.left_grip = 0.9;
    km_inc.step(bse, tse += 20'000'000LL, /*active=*/true, true, false, true, false);
    km_inc.resetOnSessionEnd();
    ose = km_inc.step(bse, tse += 20'000'000LL, /*active=*/false, true, false, true, false);
    assert(ose.engage_requested);

    // Strict hold_on_stream_loss=true: clean new session arriving while already safely in CONTROL_HOLD
    // after resetOnSessionEnd() MUST NOT fire a false 380 ms comm_fault haptic!
    DualModeConfig cfg_strict = cfg;
    cfg_strict.hold_on_stream_loss = true;
    DualModeKeymap km_strict_end(cfg_strict);
    km_strict_end.resetOnSessionEnd();
    bse = DualModeButtons{};
    ose = km_strict_end.step(bse, tse += 1'000'000'000LL, /*active=*/false, /*session_started=*/true,
                             /*interrupted=*/true, /*hmd_valid=*/true, /*base_moving=*/false,
                             /*controllers_tracking_valid=*/true, /*is_comm_gap=*/true);
    assert(!ose.fault_hold_triggered && ose.haptics.empty());
    assert(km_strict_end.mode() == OperationMode::kWork && !km_strict_end.foldArmEnabled() &&
           !km_strict_end.workBaseLinkageEnabled());
    std::cout << "DualModeKeymap resetOnSessionEnd() regression tests PASS\n";
  }

}
