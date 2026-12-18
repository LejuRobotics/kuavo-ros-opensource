#include "low_level/msgs/QuestHapticCommand.hpp"
#include "low_level/msgs/QuestMotionFrame.hpp"

#include <dds/dds.hpp>

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

namespace {

leju::msg::dds_::QuestDeviceState_ makeDevice(uint8_t source, double x, double y, double z) {
  leju::msg::dds_::QuestDeviceState_ d;
  d.source(source);
  d.selection(1);  // SELECTED
  d.active(true);
  d.locate_result(0);
  d.location_flags(15);
  d.velocity_flags(3);
  d.pose_valid(true);
  d.velocity_valid(true);
  d.position().x(x);
  d.position().y(y);
  d.position().z(z);
  d.orientation().x(0.0);
  d.orientation().y(0.0);
  d.orientation().z(0.0);
  d.orientation().w(1.0);
  d.linear_velocity().x(0.0);
  d.linear_velocity().y(0.0);
  d.linear_velocity().z(0.0);
  d.angular_velocity().x(0.0);
  d.angular_velocity().y(0.0);
  d.angular_velocity().z(0.0);
  return d;
}

leju::msg::dds_::QuestControllerInput_ makeInput(bool valid, uint64_t sync_gen,
                                                 float grip, float trigger,
                                                 float sx = 0.0f, float sy = 0.0f,
                                                 bool first = false, bool second = false) {
  leju::msg::dds_::QuestControllerInput_ in;
  in.valid(valid);
  in.stick_x(valid ? sx : 0.0f);
  in.stick_y(valid ? sy : 0.0f);
  in.trigger(valid ? trigger : 0.0f);
  in.grip(valid ? grip : 0.0f);
  in.first_pressed(valid ? first : false);
  in.second_pressed(valid ? second : false);
  in.first_touched(false);
  in.second_touched(false);
  in.sync_generation(valid ? sync_gen : 0ULL);
  return in;
}

int64_t steadyNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

}  // namespace

// Publishes scripted QRT1 QuestMotionFrame_ packets over CycloneDDS using the exact
// topic name and kSensorsQos from leju-robot-core (zhongxu/feat/quest-qrt1-protocol).
int main(int argc, char** argv) {
  const int domain_id = argc > 1 ? std::atoi(argv[1]) : 197;
  const std::string topic_name = argc > 2 ? argv[2] : "rt/teleoperation/quest/motion_frame";

  dds::domain::DomainParticipant participant(static_cast<uint32_t>(domain_id));
  dds::topic::Topic<leju::msg::dds_::QuestMotionFrame_> topic(participant, topic_name);
  dds::pub::Publisher publisher(participant);

  dds::pub::qos::DataWriterQos wqos;
  wqos.policy(dds::core::policy::History::KeepLast(5));
  wqos.policy(dds::core::policy::Reliability::BestEffort());
  wqos.policy(dds::core::policy::Durability::Volatile());
  wqos.policy(dds::core::policy::Liveliness::Automatic(dds::core::Duration::infinite()));

  dds::pub::DataWriter<leju::msg::dds_::QuestMotionFrame_> writer(publisher, topic, wqos);

  dds::topic::Topic<leju::msg::dds_::QuestHapticCommand_> haptic_topic(
      participant, "rt/teleoperation/quest/haptic_command");
  dds::sub::Subscriber subscriber(participant);
  dds::sub::qos::DataReaderQos hqos;
  hqos.policy(dds::core::policy::History::KeepLast(16));
  hqos.policy(dds::core::policy::Reliability::BestEffort());
  hqos.policy(dds::core::policy::Durability::Volatile());
  hqos.policy(dds::core::policy::Liveliness::Automatic(dds::core::Duration::infinite()));
  dds::sub::DataReader<leju::msg::dds_::QuestHapticCommand_> haptic_reader(subscriber, haptic_topic, hqos);
  std::this_thread::sleep_for(std::chrono::milliseconds(120));

  // Wait up to 5 seconds for subscriber discovery.
  for (int i = 0; i < 250; ++i) {
    if (writer.publication_matched_status().current_count() > 0) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  if (writer.publication_matched_status().current_count() == 0) {
    std::cerr << "No DDS subscriber matched on domain " << domain_id << " topic " << topic_name << "\n";
    return 2;
  }

  uint64_t seq = 0;
  uint64_t sync_gen = 1000;
  uint32_t epoch = 1;
  int64_t pose_ns = 100'000'000'000LL;

  auto sendFrame = [&](double right_dx_xr,
                       bool r_valid, uint8_t r_source,
                       float lg, float rg, float lt, float rt,
                       float rx_stick,
                       bool x_btn, bool y_btn, bool a_btn, bool b_btn) {
    ++seq;
    ++sync_gen;
    pose_ns += 10'000'000LL;
    leju::msg::dds_::QuestMotionFrame_ msg;
    const int64_t now_ns = steadyNs();
    msg.header().stamp().sec(static_cast<int32_t>(now_ns / 1'000'000'000LL));
    msg.header().stamp().nanosec(static_cast<uint32_t>(now_ns % 1'000'000'000LL));
    msg.sample_seq(seq);
    msg.tx_seq(seq);
    msg.pose_time_ns(pose_ns);
    msg.query_end_ns(pose_ns + 500'000LL);
    msg.send_time_ns(pose_ns + 1'000'000LL);
    msg.xr_time(pose_ns);
    msg.sync_generation(sync_gen);
    msg.tracking_epoch(epoch);
    msg.reference_space(1);  // LOCAL_FLOOR
    // OpenXR (+X right, +Y up, +Z back)
    msg.hmd(makeDevice(1, 0.0, 1.55, 0.0));
    msg.left_grip(makeDevice(2, -0.25, 1.25, -0.35));
    msg.right_grip(makeDevice(r_source, 0.25 + right_dx_xr, 1.25, -0.35));
    msg.left_input(makeInput(true, sync_gen, lg, lt, 0.0f, 0.0f, x_btn, y_btn));
    msg.right_input(makeInput(r_valid, sync_gen, rg, rt, rx_stick, 0.0f, a_btn, b_btn));
    writer.write(msg);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  };

  // Phase 1: Idle stream (10 frames, ~100 ms)
  for (int i = 0; i < 10; ++i) {
    sendFrame(0.0, true, 2, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false, false, false, false);
  }
  // Phase 2: Prepare (both_grips + X + A) -> engages WORK mode
  for (int i = 0; i < 8; ++i) {
    sendFrame(0.0, true, 2, 1.0f, 1.0f, 0.2f, 0.8f, 0.0f, true, false, true, false);
  }
  // Phase 3: Active tracking with right arm moving +X_xr (robot -Y) and trigger=0.8
  for (int i = 0; i < 15; ++i) {
    sendFrame(0.05, true, 2, 1.0f, 1.0f, 0.2f, 0.8f, 0.7f, false, false, false, false);
  }
  // Phase 4: Transient DETACHED / right_input.valid=false (~60 ms < 150 ms grace)
  // Sticks must zero immediately while right_grip and trigger stay held.
  for (int i = 0; i < 6; ++i) {
    sendFrame(0.06, false, 3, 1.0f, 0.0f, 0.2f, 0.0f, 0.0f, false, false, false, false);
  }
  // Phase 5: Sustained DETACHED / right_input.valid=false (+200 ms -> > 150 ms grace)
  // Right arm must safely release grip (arm_release_hold[1]=true) while preserving trigger=0.8.
  for (int i = 0; i < 20; ++i) {
    sendFrame(0.07, false, 3, 1.0f, 0.0f, 0.2f, 0.0f, 0.0f, false, false, false, false);
  }
  // Phase 6: Right input recovers + B click -> switches WORK -> MOVE mode
  for (int i = 0; i < 6; ++i) {
    sendFrame(0.07, true, 2, 1.0f, 1.0f, 0.2f, 0.8f, 0.0f, false, false, false, false);
  }
  for (int i = 0; i < 5; ++i) {
    sendFrame(0.07, true, 2, 1.0f, 1.0f, 0.2f, 0.8f, 0.0f, false, false, false, true);
  }
  for (int i = 0; i < 10; ++i) {
    sendFrame(0.07, true, 2, 1.0f, 1.0f, 0.2f, 0.8f, 0.0f, false, false, false, false);
  }
  // Phase 7: Simulate QRT1 gateway reconnect (tx_seq restarts at 1) -> must bump epoch & HOLD
  seq = 0;
  for (int i = 0; i < 10; ++i) {
    sendFrame(0.07, true, 2, 1.0f, 1.0f, 0.2f, 0.8f, 0.0f, false, false, false, false);
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  auto h_samples = haptic_reader.take();
  int haptic_cnt = 0;
  bool got_ready_voice = false;
  for (const auto& hs : h_samples) {
    if (!hs.info().valid()) continue;
    ++haptic_cnt;
    if (hs.data().voice_code() == 102u) got_ready_voice = true;
  }
  if (haptic_cnt == 0 || !got_ready_voice) {
    std::fprintf(stderr, "Expected forwarded DDS QuestHapticCommand_ (voice 102), got cnt=%d ready=%d\n",
                 haptic_cnt, int(got_ready_voice));
    return 2;
  }
  return 0;
}
