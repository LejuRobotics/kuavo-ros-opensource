#include "wheel_arm_abs_vel/rigid_teleop/quest_dds_frame.h"
#include "wheel_arm_abs_vel/VrHapticEvent.h"

#include "low_level/msgs/QuestHapticCommand.hpp"
#include "low_level/msgs/QuestMotionFrame.hpp"

#include <dds/dds.hpp>
#include <kuavo_msgs/JoySticks.h>
#include <ros/ros.h>

#include <algorithm>
#include <cmath>
#include <mutex>

#include <cstdlib>
#include <string>

namespace {

namespace rt = rigid_teleop;

std::string buildInlineXml(const std::string& nic) {
  if (nic.empty()) return {};
  return std::string(R"(<?xml version="1.0" encoding="UTF-8"?>)") +
         R"(<CycloneDDS xmlns="https://cdds.io/config"><Domain Id="any">)" +
         R"(<General><Interfaces><NetworkInterface autodetermine="false" name=")" + nic +
         R"(" priority="default" multicast="default"/></Interfaces></General>)" +
         R"(</Domain></CycloneDDS>)";
}

rt::QuestDdsDeviceState extractDevice(const leju::msg::dds_::QuestDeviceState_& src) {
  rt::QuestDdsDeviceState dst;
  dst.source = src.source();
  dst.selection = src.selection();
  dst.active = src.active();
  dst.locate_result = src.locate_result();
  dst.location_flags = src.location_flags();
  dst.velocity_flags = src.velocity_flags();
  dst.pose_valid = src.pose_valid();
  dst.velocity_valid = src.velocity_valid();
  dst.px = src.position().x();
  dst.py = src.position().y();
  dst.pz = src.position().z();
  dst.qx = src.orientation().x();
  dst.qy = src.orientation().y();
  dst.qz = src.orientation().z();
  dst.qw = src.orientation().w();
  dst.vx = src.linear_velocity().x();
  dst.vy = src.linear_velocity().y();
  dst.vz = src.linear_velocity().z();
  dst.wx = src.angular_velocity().x();
  dst.wy = src.angular_velocity().y();
  dst.wz = src.angular_velocity().z();
  return dst;
}

rt::QuestDdsControllerInput extractInput(const leju::msg::dds_::QuestControllerInput_& src) {
  rt::QuestDdsControllerInput dst;
  dst.valid = src.valid();
  dst.stick_x = src.stick_x();
  dst.stick_y = src.stick_y();
  dst.trigger = src.trigger();
  dst.grip = src.grip();
  dst.first_pressed = src.first_pressed();
  dst.second_pressed = src.second_pressed();
  dst.first_touched = src.first_touched();
  dst.second_touched = src.second_touched();
  dst.sync_generation = src.sync_generation();
  return dst;
}

rt::QuestDdsMotionSample extractSample(const leju::msg::dds_::QuestMotionFrame_& msg) {
  rt::QuestDdsMotionSample out;
  out.sample_seq = msg.sample_seq();
  out.tx_seq = msg.tx_seq();
  out.pose_time_ns = msg.pose_time_ns();
  out.query_end_ns = msg.query_end_ns();
  out.send_time_ns = msg.send_time_ns();
  out.xr_time = msg.xr_time();
  out.sync_generation = msg.sync_generation();
  out.tracking_epoch = msg.tracking_epoch();
  out.reference_space = msg.reference_space();
  out.hmd = extractDevice(msg.hmd());
  out.left_grip = extractDevice(msg.left_grip());
  out.right_grip = extractDevice(msg.right_grip());
  out.left_input = extractInput(msg.left_input());
  out.right_input = extractInput(msg.right_input());
  return out;
}

int defaultDomainId() {
  if (const char* env = std::getenv("DOMAIN_ID")) {
    char* end = nullptr;
    const long val = std::strtol(env, &end, 10);
    if (end != env && end != nullptr && *end == '\0' && val >= 0) {
      return static_cast<int>(val);
    }
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "quest_dds_rigid_bridge");
  ros::NodeHandle nh;
  ros::NodeHandle priv("~");

  const int domain_id = priv.param("dds_domain_id", defaultDomainId());
  const std::string dds_topic =
      priv.param<std::string>("dds_topic", "rt/teleoperation/quest/motion_frame");
  const std::string dds_nic = priv.param<std::string>("dds_network_interface", "");
  const std::string output_frame_topic =
      priv.param<std::string>("output_frame_topic", "/wheel_arm/vr_rigid_frame");
  const std::string output_joy_topic =
      priv.param<std::string>("output_joy_topic", "/quest_joystick_data");
  const std::string input_haptic_topic =
      priv.param<std::string>("input_haptic_topic", "/wheel_arm/vr_haptic_event");
  const std::string dds_haptic_topic =
      priv.param<std::string>("dds_haptic_topic", "rt/teleoperation/quest/haptic_command");

  rt::QuestDdsBridgeConfig cfg;
  cfg.nominal_rate_hz = priv.param("nominal_rate_hz", 120.0);
  const double max_source_age_ms = priv.param("max_source_age_ms", 25.0);
  cfg.max_source_age_ns =
      max_source_age_ms > 0.0 ? static_cast<int64_t>(max_source_age_ms * 1e6) : 0LL;
  cfg.stream_reset_gap_ns =
      static_cast<int64_t>(std::max(0.0, priv.param("stream_reset_gap_s", 0.35)) * 1e9);
  cfg.input_invalid_hold_ns =
      static_cast<int64_t>(std::max(0.0, priv.param("input_invalid_hold_s", 0.50)) * 1e9);
  const int64_t disconnect_timeout_ns =
      static_cast<int64_t>(std::max(0.1, priv.param("disconnect_timeout_s", 1.0)) * 1e9);

  if (domain_id < 0 || dds_topic.empty()) {
    ROS_ERROR("[quest_dds_rigid_bridge] Invalid dds_domain_id=%d or empty dds_topic", domain_id);
    return 1;
  }

  auto frame_pub = nh.advertise<wheel_arm_abs_vel::VrRigidTeleopFrame>(output_frame_topic, 1);
  auto joy_pub = nh.advertise<kuavo_msgs::JoySticks>(output_joy_topic, 1);

  dds::domain::DomainParticipant participant(
      static_cast<uint32_t>(domain_id),
      dds::domain::qos::DomainParticipantQos{},
      nullptr,
      dds::core::status::StatusMask::none(),
      buildInlineXml(dds_nic));

  dds::topic::Topic<leju::msg::dds_::QuestMotionFrame_> topic(participant, dds_topic);
  dds::sub::Subscriber subscriber(participant);

  // Match leju::dds::kSensorsQos: KeepLast(5), BestEffort, Volatile, Automatic(infinite).
  dds::sub::qos::DataReaderQos rqos;
  rqos.policy(dds::core::policy::History::KeepLast(5));
  rqos.policy(dds::core::policy::Reliability::BestEffort());
  rqos.policy(dds::core::policy::Durability::Volatile());
  rqos.policy(dds::core::policy::Liveliness::Automatic(dds::core::Duration::infinite()));

  dds::sub::DataReader<leju::msg::dds_::QuestMotionFrame_> reader(subscriber, topic, rqos);
  dds::core::cond::StatusCondition data_cond(reader);
  data_cond.enabled_statuses(dds::core::status::StatusMask::data_available());
  dds::core::cond::WaitSet waitset;
  waitset.attach_condition(data_cond);

  dds::topic::Topic<leju::msg::dds_::QuestHapticCommand_> haptic_dds_topic(participant, dds_haptic_topic);
  dds::pub::Publisher dds_publisher(participant);
  dds::pub::qos::DataWriterQos wqos;
  wqos.policy(dds::core::policy::History::KeepLast(8));
  wqos.policy(dds::core::policy::Reliability::BestEffort());
  wqos.policy(dds::core::policy::Durability::Volatile());
  wqos.policy(dds::core::policy::Liveliness::Automatic(dds::core::Duration::infinite()));
  dds::pub::DataWriter<leju::msg::dds_::QuestHapticCommand_> haptic_writer(
      dds_publisher, haptic_dds_topic, wqos);
  std::mutex haptic_writer_mtx;
  uint64_t haptic_cmd_seq = 0;

  auto haptic_sub = nh.subscribe<wheel_arm_abs_vel::VrHapticEvent>(
      input_haptic_topic, 16,
      [&](const wheel_arm_abs_vel::VrHapticEvent::ConstPtr& ev) {
        if (!ev) return;
        leju::msg::dds_::QuestHapticCommand_ cmd;
        const ros::WallTime wall_now = ros::WallTime::now();
        cmd.header().stamp().sec(static_cast<int32_t>(wall_now.sec));
        cmd.header().stamp().nanosec(static_cast<uint32_t>(wall_now.nsec));
        cmd.hand(ev->hand_mask);
        cmd.pattern(ev->pattern);
        cmd.priority(ev->priority);
        cmd.amplitude(std::clamp(ev->amplitude, 0.0f, 1.0f));
        cmd.duration_s(std::max(0.0f, static_cast<float>(ev->pulse_ms) * 1.0e-3f));
        cmd.gap_s(std::max(0.0f, static_cast<float>(ev->gap_ms) * 1.0e-3f));
        cmd.repeat_count(std::max<uint16_t>(1u, ev->pulse_count));
        cmd.reason(ev->reason.substr(0, 95));
        cmd.voice_code(ev->voice_code);
        cmd.voice_interrupt(ev->voice_interrupt);
        cmd.voice_ttl_ms(ev->voice_ttl_ms > 0 ? ev->voice_ttl_ms : 2000u);
        std::lock_guard<std::mutex> lk(haptic_writer_mtx);
        cmd.command_seq(++haptic_cmd_seq);
        try {
          haptic_writer.write(cmd);
        } catch (const std::exception& e) {
          ROS_WARN_THROTTLE(2.0, "[quest_dds_rigid_bridge] DDS haptic write error: %s", e.what());
        }
      });
  ros::AsyncSpinner haptic_spinner(1);
  haptic_spinner.start();

  rt::QuestDdsBridgeAdapter adapter(cfg);
  bool connected = false;
  int64_t last_accepted_ns = 0;

  auto setDisconnected = [&]() {
    if (connected) {
      nh.setParam("/quest3/connected", false);
      connected = false;
      ROS_WARN("[quest_dds_rigid_bridge] QuestMotionFrame stream disconnected (timeout)");
    }
  };

  nh.setParam("/quest3/connected", false);
  ROS_INFO("[quest_dds_rigid_bridge] Subscribing DDS domain=%d topic='%s' nic='%s' -> ROS '%s'",
           domain_id, dds_topic.c_str(), dds_nic.empty() ? "auto" : dds_nic.c_str(),
           output_frame_topic.c_str());

  while (ros::ok()) {
    try {
      waitset.wait(dds::core::Duration::from_millisecs(20));
    } catch (const dds::core::TimeoutError&) {
      // Periodic wake-up for ROS shutdown and disconnect timeout checks.
    } catch (const std::exception& e) {
      ROS_WARN_THROTTLE(2.0, "[quest_dds_rigid_bridge] DDS wait error: %s", e.what());
    }

    auto samples = reader.take();
    for (const auto& sample : samples) {
      if (!sample.info().valid()) continue;
      const int64_t rx_ns = rt::hostTimeNs();
      const auto decoded = extractSample(sample.data());
      wheel_arm_abs_vel::VrRigidTeleopFrame out;
      std::string reason;
      if (!adapter.convert(decoded, rx_ns, out, &reason)) {
        ROS_WARN_THROTTLE(2.0, "[quest_dds_rigid_bridge] Rejected QuestMotionFrame: %s (tx_seq=%llu)",
                          reason.c_str(), static_cast<unsigned long long>(decoded.tx_seq));
        continue;
      }
      if (!connected) {
        nh.setParam("/quest3/connected", true);
        connected = true;
        ROS_INFO("[quest_dds_rigid_bridge] Connected to DDS QuestMotionFrame stream (epoch=%u)",
                 out.tracking_epoch);
      }
      out.header.stamp = ros::Time::now();
      frame_pub.publish(out);
      joy_pub.publish(out.buttons);
      last_accepted_ns = rx_ns;

      ROS_INFO_THROTTLE(
          5.0,
          "[quest_dds_rigid_bridge] accepted=%llu rejected=%llu resets=%llu epoch=%u "
          "pose_valid=[L:%d,R:%d,H:%d] in_valid=[L:%d,R:%d]",
          static_cast<unsigned long long>(adapter.acceptedCount()),
          static_cast<unsigned long long>(adapter.rejectedCount()),
          static_cast<unsigned long long>(adapter.streamResetCount()),
          out.tracking_epoch,
          static_cast<int>(out.pose_valid[0]),
          static_cast<int>(out.pose_valid[1]),
          static_cast<int>(out.pose_valid[2]),
          static_cast<int>(decoded.left_input.valid),
          static_cast<int>(decoded.right_input.valid));
    }

    if (connected && (rt::hostTimeNs() - last_accepted_ns) >= disconnect_timeout_ns) {
      setDisconnected();
    }
    ros::spinOnce();
  }

  haptic_spinner.stop();
  setDisconnected();
  reader.close();
  return 0;
}
