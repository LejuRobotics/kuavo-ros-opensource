#include "wheel_arm_abs_vel/rigid_teleop/quest_dds_frame.h"

#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>

namespace rt = rigid_teleop;

namespace {

rt::QuestDdsDeviceState makeDevice(uint8_t source, double px, double py, double pz,
                                   double qx, double qy, double qz, double qw,
                                   double vx, double vy, double vz,
                                   double wx, double wy, double wz) {
  rt::QuestDdsDeviceState d;
  d.source = source;
  d.selection = rt::QuestDdsEnum::kSelectionSelected;
  d.active = true;
  d.locate_result = 0;
  d.location_flags = 15;
  d.velocity_flags = 3;
  d.pose_valid = true;
  d.velocity_valid = true;
  d.px = px; d.py = py; d.pz = pz;
  d.qx = qx; d.qy = qy; d.qz = qz; d.qw = qw;
  d.vx = vx; d.vy = vy; d.vz = vz;
  d.wx = wx; d.wy = wy; d.wz = wz;
  return d;
}

rt::QuestDdsMotionSample makeValidSample(uint64_t seq, int64_t pose_ns, uint32_t epoch = 9) {
  rt::QuestDdsMotionSample s;
  s.sample_seq = seq;
  s.tx_seq = seq;
  s.pose_time_ns = pose_ns;
  s.query_end_ns = pose_ns + 85'989LL;
  s.send_time_ns = pose_ns + 185'937LL;
  s.xr_time = pose_ns;
  s.sync_generation = 119847ULL + seq;
  s.tracking_epoch = epoch;
  s.reference_space = rt::QuestDdsEnum::kSpaceLocalFloor;
  // Exact recorded values from robot-observer-qrt1-v1-complete-20261204/protos/fixtures/quality_frame.json.
  s.hmd = makeDevice(rt::QuestDdsEnum::kRouteView,
                     -0.0115042068, 1.56897724, -0.0279405415,
                     0.022698069, -0.009947, -0.00202995236, -0.9996909,
                     -0.0005885714, 0.009679473, 0.00182623381,
                     0.04130473, 0.0291852169, -0.00201813434);
  s.left_grip = makeDevice(rt::QuestDdsEnum::kRouteHand,
                           -0.08573641, 1.30564046, -0.318754852,
                           0.6567188, -0.114936471, -0.0447813533, 0.7439791,
                           0.00142536068, -0.00070875, -0.009121558,
                           -0.188117489, 0.08364195, -0.0431518033);
  s.right_grip = makeDevice(rt::QuestDdsEnum::kRouteHand,
                            0.05359661, 1.30446136, -0.3113147,
                            -0.641405761, -0.139435753, -0.0398511477, -0.7533713,
                            1.08615468e-05, 0.00037548985, -0.00194339093,
                            -0.0243667141, 0.0182291213, -0.0106329909);
  s.left_input.valid = true;
  s.left_input.sync_generation = s.sync_generation;
  s.left_input.stick_x = 0.25f;
  s.left_input.stick_y = -0.5f;
  s.left_input.trigger = 0.75f;
  s.left_input.grip = 0.9f;
  s.left_input.first_pressed = true;
  s.left_input.second_touched = true;

  s.right_input.valid = true;
  s.right_input.sync_generation = s.sync_generation;
  s.right_input.stick_x = -0.4f;
  s.right_input.stick_y = 0.6f;
  s.right_input.trigger = 0.8f;
  s.right_input.grip = 0.95f;
  s.right_input.second_pressed = true;
  s.right_input.first_touched = true;
  return s;
}

void testRealFixtureAndCoordinateTransform() {
  rt::QuestDdsBridgeAdapter adapter;
  auto sample = makeValidSample(1, 23'152'902'961'869LL, 9);
  wheel_arm_abs_vel::VrRigidTeleopFrame out;
  std::string reason;
  assert(adapter.convert(sample, 100'000'000'000LL, out, &reason));
  assert(out.header.frame_id == "vr_tracking_robot_axes");
  assert(out.legacy_quest == false);
  assert(out.pose_time_domain == rt::QuestDdsEnum::kPoseTimeMonotonicNow);
  assert(out.frame_seq == 1);
  assert(out.tracking_epoch == 9);
  assert(std::abs(out.nominal_rate_hz - 120.0f) < 1e-4f);
  assert(out.pose_valid[0] && out.pose_valid[1] && out.pose_valid[2]);
  assert(out.twist_valid[0] && out.twist_valid[1] && out.twist_valid[2]);

  // Verify OpenXR (+X right, +Y up, +Z back) -> Robot (+X forward, +Y left, +Z up): (-z, -x, y).
  assert(std::abs(out.pose[2].position.x - 0.0279405415) < 1e-9);
  assert(std::abs(out.pose[2].position.y - 0.0115042068) < 1e-9);
  assert(std::abs(out.pose[2].position.z - 1.56897724) < 1e-9);
  assert(std::abs(out.pose[0].position.x - 0.318754852) < 1e-9);
  assert(std::abs(out.pose[0].position.y - 0.08573641) < 1e-9);
  assert(std::abs(out.pose[0].position.z - 1.30564046) < 1e-9);
  assert(std::abs(out.twist[0].linear.x - 0.009121558) < 1e-9);
  assert(std::abs(out.twist[0].angular.y - 0.188117489) < 1e-9);
  for (int i = 0; i < 3; ++i) {
    assert(rt::validPose(rt::readPose(out.pose[i])));
  }

  // Verify buttons copied cleanly.
  assert(std::abs(out.buttons.left_grip - 0.9f) < 1e-6f);
  assert(std::abs(out.buttons.right_trigger - 0.8f) < 1e-6f);
  assert(out.buttons.left_first_button_pressed);
  assert(out.buttons.left_second_button_touched);
  assert(out.buttons.right_second_button_pressed);
  assert(out.buttons.right_first_button_touched);
}

void testIndependentValidityAndDetachedInputFailsafe() {
  // Default config provides a 500 ms chest-FOV grace window before dropping grip on input loss.
  rt::QuestDdsBridgeConfig default_cfg;
  assert(default_cfg.input_invalid_hold_ns == 500'000'000LL);

  rt::QuestDdsBridgeConfig cfg;
  cfg.input_invalid_hold_ns = 150'000'000LL;
  rt::QuestDdsBridgeAdapter adapter(cfg);

  int64_t rx = 1'000'000'000LL;
  int64_t pose = 20'000'000'000LL;
  wheel_arm_abs_vel::VrRigidTeleopFrame out;

  // Frame 1: valid HAND + valid inputs (both grips held, trigger=0.8, B pressed, stick_x=-0.4).
  auto s1 = makeValidSample(1, pose, 3);
  assert(adapter.convert(s1, rx, out));
  assert(out.buttons.right_grip > 0.9f);
  assert(out.buttons.right_second_button_pressed);
  assert(std::abs(out.buttons.right_x - (-0.4f)) < 1e-6f);

  // Frame 2 (+50 ms): right switches to DETACHED -> pose_valid=true, velocity_valid=false,
  // right_input.valid=false with zero placeholders (must NOT release grip or fabricate B release!).
  rx += 50'000'000LL;
  pose += 50'000'000LL;
  auto s2 = makeValidSample(2, pose, 3);
  s2.right_grip.source = rt::QuestDdsEnum::kRouteDetached;
  s2.right_grip.velocity_valid = false;
  s2.right_grip.vx = s2.right_grip.vy = s2.right_grip.vz = 0.;
  s2.right_input = rt::QuestDdsControllerInput{};  // valid=false, all zeros
  assert(adapter.convert(s2, rx, out));
  assert(out.pose_valid[1] && !out.twist_valid[1]);
  assert(out.buttons.right_x == 0.0f && out.buttons.right_y == 0.0f);  // sticks zeroed immediately
  assert(std::abs(out.buttons.right_grip - 0.95f) < 1e-6f);          // grip held during grace
  assert(std::abs(out.buttons.right_trigger - 0.8f) < 1e-6f);        // trigger preserved
  assert(out.buttons.right_second_button_pressed);                   // no fake release edge

  // Frame 3 (+110 ms more -> 160 ms since last valid right input): sustained input loss.
  // Grip & buttons drop cleanly for arm_release_hold, while trigger stays preserved!
  rx += 110'000'000LL;
  pose += 110'000'000LL;
  auto s3 = makeValidSample(3, pose, 3);
  s3.right_grip.source = rt::QuestDdsEnum::kRouteDetached;
  s3.right_input = rt::QuestDdsControllerInput{};
  assert(adapter.convert(s3, rx, out));
  assert(out.buttons.right_x == 0.0f && out.buttons.right_y == 0.0f);
  assert(out.buttons.right_grip == 0.0f);
  assert(!out.buttons.right_second_button_pressed);
  assert(std::abs(out.buttons.right_trigger - 0.8f) < 1e-6f);

  // Frame 4 (+8 ms): left_input claims valid=true but wrong sync_generation -> treated invalid.
  rx += 8'000'000LL;
  pose += 8'000'000LL;
  auto s4 = makeValidSample(4, pose, 3);
  s4.left_input.valid = true;
  s4.left_input.sync_generation = s4.sync_generation - 1;  // mismatch!
  s4.left_input.stick_x = 0.99f;
  s4.left_input.grip = 0.0f;
  assert(adapter.convert(s4, rx, out));
  assert(out.buttons.left_x == 0.0f);  // rejected bogus stick
  assert(std::abs(out.buttons.left_grip - 0.9f) < 1e-6f);  // held within grace window
}

void testOrderingEpochAndStreamRestart() {
  rt::QuestDdsBridgeAdapter adapter;
  wheel_arm_abs_vel::VrRigidTeleopFrame out;
  std::string reason;

  auto s1 = makeValidSample(10, 50'000'000'000LL, 5);
  assert(adapter.convert(s1, 1'000'000'000LL, out));
  assert(out.tracking_epoch == 5 && out.frame_seq == 1);

  // Duplicate / out-of-order within same stream rejected.
  assert(!adapter.convert(s1, 1'008'000'000LL, out, &reason));
  assert(reason == "order");

  // Source tracking_epoch increment bumps output epoch.
  auto s2 = makeValidSample(11, 50'008'000'000LL, 6);
  assert(adapter.convert(s2, 1'016'000'000LL, out));
  assert(out.tracking_epoch == 6 && out.frame_seq == 2);

  // Reference space change bumps output epoch even if source epoch unchanged.
  auto s3 = makeValidSample(12, 50'016'000'000LL, 6);
  s3.reference_space = rt::QuestDdsEnum::kSpaceStage;
  assert(adapter.convert(s3, 1'024'000'000LL, out));
  assert(out.tracking_epoch == 7 && out.frame_seq == 3);

  // Gateway reconnect (tx_seq restarts at 1) bumps output epoch, clears cached button hold,
  // and keeps frame_seq strictly monotonic.
  auto s4 = makeValidSample(1, 50'100'000'000LL, 6);
  s4.left_input = rt::QuestDdsControllerInput{};  // invalid on new stream -> zeros, not stale hold
  assert(adapter.convert(s4, 1'100'000'000LL, out));
  assert(out.tracking_epoch == 8 && out.frame_seq == 4);
  assert(adapter.streamResetCount() == 1);
  assert(out.buttons.left_grip == 0.0f && out.buttons.left_trigger == 0.0f);

  // Long host gap (> 350 ms) also triggers stream reset and bumps epoch.
  auto s5 = makeValidSample(20, 50'600'000'000LL, 6);
  assert(adapter.convert(s5, 1'600'000'000LL, out));
  assert(out.tracking_epoch == 9 && out.frame_seq == 5);
  assert(adapter.streamResetCount() == 2);
}

void testRejections() {
  rt::QuestDdsBridgeAdapter adapter;
  wheel_arm_abs_vel::VrRigidTeleopFrame out;
  std::string reason;

  auto bad_space = makeValidSample(1, 10'000'000'000LL);
  bad_space.reference_space = rt::QuestDdsEnum::kSpaceUnknown;
  assert(!adapter.convert(bad_space, 1'000'000'000LL, out, &reason));
  assert(reason == "reference_space");

  auto bad_age = makeValidSample(1, 10'000'000'000LL);
  bad_age.send_time_ns = bad_age.pose_time_ns + 30'000'000LL;  // 30 ms > 25 ms
  assert(!adapter.convert(bad_age, 1'000'000'000LL, out, &reason));
  assert(reason == "source_age");

  auto bad_role = makeValidSample(1, 10'000'000'000LL);
  bad_role.hmd.source = rt::QuestDdsEnum::kRouteHand;
  assert(!adapter.convert(bad_role, 1'000'000'000LL, out, &reason));
  assert(reason == "device_source_role");

  auto bad_quat = makeValidSample(1, 10'000'000'000LL);
  bad_quat.left_grip.qw = 2.0;
  assert(!adapter.convert(bad_quat, 1'000'000'000LL, out, &reason));
  assert(reason == "invalid_pose");

  auto bad_nan = makeValidSample(1, 10'000'000'000LL);
  bad_nan.right_grip.vx = std::numeric_limits<double>::quiet_NaN();
  assert(!adapter.convert(bad_nan, 1'000'000'000LL, out, &reason));
  assert(reason == "invalid_velocity");
}

}  // namespace

int main() {
  testRealFixtureAndCoordinateTransform();
  testIndependentValidityAndDetachedInputFailsafe();
  testOrderingEpochAndStreamRestart();
  testRejections();
  std::cout << "rigid_quest_dds_bridge_test PASSED\n";
  return 0;
}
