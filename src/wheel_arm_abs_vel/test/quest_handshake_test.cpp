#include "wheel_arm_abs_vel/rigid_teleop/quest_dds_frame.h"
#include "wheel_arm_abs_vel/rigid_teleop/quest_handshake.h"
#include <array>
#include <cassert>
#include <cstdint>
#include <iostream>

using namespace rigid_teleop;

namespace {
std::array<uint8_t, kQrt1SessionIdBytes> makeId(uint8_t seed) {
  std::array<uint8_t, kQrt1SessionIdBytes> out{};
  for (size_t i = 0; i < out.size(); ++i) out[i] = static_cast<uint8_t>(seed + i);
  return out;
}

QuestDdsMotionSample makeSample(uint64_t seq, int64_t pose_ns, uint32_t epoch) {
  QuestDdsMotionSample s;
  s.sample_seq = seq;
  s.tx_seq = seq;
  s.pose_time_ns = pose_ns;
  s.query_end_ns = pose_ns + 100'000LL;
  s.send_time_ns = pose_ns + 200'000LL;
  s.xr_time = pose_ns;
  s.sync_generation = seq;
  s.tracking_epoch = epoch;
  s.reference_space = QuestDdsEnum::kSpaceLocalFloor;
  auto fill_dev = [](QuestDdsDeviceState& d, uint8_t route, double x) {
    d.source = route;
    d.selection = QuestDdsEnum::kSelectionSelected;
    d.active = true;
    d.locate_result = 0;
    d.location_flags = 15;
    d.velocity_flags = 3;
    d.pose_valid = true;
    d.velocity_valid = true;
    d.px = x; d.py = 1.2; d.pz = -0.3;
    d.qw = 1.0;
  };
  fill_dev(s.hmd, QuestDdsEnum::kRouteView, 0.0);
  fill_dev(s.left_grip, QuestDdsEnum::kRouteHand, -0.2);
  fill_dev(s.right_grip, QuestDdsEnum::kRouteHand, 0.2);
  s.left_input.valid = true; s.left_input.sync_generation = seq;
  s.right_input.valid = true; s.right_input.sync_generation = seq;
  return s;
}
}  // namespace

int main() {
  // 1. Extended deployment robot versions normalize to legacy 2-digit IDs for Quest RobotDescription.
  assert(normalizeBroadcastRobotVersion(400062) == 62);
  assert(normalizeBroadcastRobotVersion(400063) == 63);
  assert(normalizeBroadcastRobotVersion(310062) == 62);
  assert(normalizeBroadcastRobotVersion(210062) == 62);
  assert(normalizeBroadcastRobotVersion(62) == 62);
  assert(normalizeBroadcastRobotVersion(63) == 63);
  assert(normalizeBroadcastRobotVersion(45) == 45);
  assert(normalizeBroadcastRobotVersion(0) == 62);

  // 2. Virtual/non-LAN interfaces excluded from wakeup broadcast.
  assert(shouldSkipBroadcastInterface("lo"));
  assert(shouldSkipBroadcastInterface("mate"));
  assert(shouldSkipBroadcastInterface("docker0"));
  assert(shouldSkipBroadcastInterface("br-123456"));
  assert(shouldSkipBroadcastInterface("veth9a8b"));
  assert(shouldSkipBroadcastInterface("virbr0"));
  assert(!shouldSkipBroadcastInterface("enp3s0"));
  assert(!shouldSkipBroadcastInterface("wlp4s0"));
  assert(!shouldSkipBroadcastInterface("ap0"));

  // 3. QRT1 handshake: keep session_id stable across waiting_native_120hz_routes for full 5s,
  //    suppress "hi" once QRT1 responds, and pace RobotDescription at 1 Hz (never 4 Hz storm).
  QuestHandshakePolicy policy(QuestProtocolMode::kAuto);
  uint8_t next_seed = 10;
  auto gen_id = [&]() { return makeId(next_seed++); };
  int64_t now = 1'000'000'000LL;
  const auto id0 = gen_id();
  policy.initSession(id0, now);

  // Initial tick sends beacon + hi + QRT1 Hello.
  auto act = policy.pollWaiting(now, gen_id);
  assert(act.send_beacon && act.send_hi && act.send_qrt1_hello && !act.rotated_session);
  assert(policy.nextWakeDeadlineNs(now) > now);

  // Quest replies with QRT1 HelloAck(accepted=false, waiting_native_120hz_routes).
  now += 20'000'000LL;
  policy.onQrt1PacketSeen(now);
  // Over the next 4.5 seconds, session_id MUST stay identical to id0 and "hi" MUST stay suppressed!
  int beacon_count = 0, hello_count = 0;
  for (int i = 0; i < 9; ++i) {
    now += 500'000'000LL;
    act = policy.pollWaiting(now, gen_id);
    assert(!act.rotated_session);
    assert(policy.sessionId() == id0);
    assert(!act.send_hi);  // QRT1 active -> no conflicting "hi"!
    assert(policy.nextWakeDeadlineNs(now) > now);
    if (act.send_beacon) ++beacon_count;
    if (act.send_qrt1_hello) ++hello_count;
    policy.onQrt1PacketSeen(now + 10'000'000LL);
  }
  assert(beacon_count >= 4 && beacon_count <= 5);
  assert(hello_count == 9);

  // At >= 5s from session start, session_id rotates ONCE and keeps id0 in prev_session_id so a
  // delayed HelloAck(accepted=true) for id0 is STILL accepted and promoted!
  now += 600'000'000LL;
  act = policy.pollWaiting(now, gen_id);
  assert(act.rotated_session);
  assert(policy.sessionId() != id0);
  bool matched_prev = false;
  assert(policy.matchesCurrentOrPreviousSession(id0.data(), id0.size(), &matched_prev));
  assert(matched_prev);
  const auto stream0 = makeId(200);
  assert(policy.acceptHelloAck(id0.data(), id0.size(), stream0.data(), stream0.size(), now + 5'000'000LL));
  assert(policy.hasStream());
  assert(policy.sessionId() == id0);
  assert(policy.streamId() == stream0);

  // 4. Disconnect + live pre-restart session adoption in 150 ms.
  now += 2'000'000'000LL;
  policy.onDisconnected(gen_id(), now);
  assert(!policy.hasStream());
  assert(!policy.canAdoptLiveMotion(now + 10'000'000LL));
  assert(!policy.canAdoptLiveMotion(now + 100'000'000LL));
  assert(policy.canAdoptLiveMotion(now + 170'000'000LL));
  const auto old_sess = makeId(88);
  const auto old_stream = makeId(99);
  assert(policy.adoptLiveSession(old_sess.data(), old_sess.size(), old_stream.data(), old_stream.size(), now + 170'000'000LL));
  assert(policy.hasStream() && policy.sessionId() == old_sess && policy.streamId() == old_stream);

  // 5. Legacy fallback resumes "hi" if QRT1 stays completely silent >= 5s.
  now += 1'000'000'000LL;
  policy.onDisconnected(gen_id(), now);
  policy.onQrt1PacketSeen(now);
  now += 500'000'000LL;
  assert(!policy.pollWaiting(now, gen_id).send_hi);
  now += 5'000'000'000LL;
  assert(policy.pollWaiting(now, gen_id).send_hi);

  // 6. QuestDdsBridgeAdapter::markSessionReset accepts quick reconnect (<350 ms) with lower tx_seq
  //    while preserving monotonic frame_seq and incrementing tracking_epoch.
  QuestDdsBridgeAdapter adapter;
  wheel_arm_abs_vel::VrRigidTeleopFrame f1, f2;
  std::string reason;
  assert(adapter.convert(makeSample(500, 10'000'000'000LL, 14), 10'000'000'000LL, f1, &reason));
  adapter.markSessionReset();
  // Quick reconnect 50ms later with tx_seq=200 (above restart_seq_threshold but below 500!)
  assert(adapter.convert(makeSample(200, 5'000'000'000LL, 2), 10'050'000'000LL, f2, &reason));
  assert(f2.frame_seq == f1.frame_seq + 1);
  assert(f2.tracking_epoch == f1.tracking_epoch + 1);

  std::cout << "PASS: quest_handshake_test (version normalization, interface filter, stable 5s session, delayed ack promotion, live adoption, adapter reset)\n";
  return 0;
}
