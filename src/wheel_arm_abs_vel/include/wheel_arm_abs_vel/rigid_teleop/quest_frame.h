#pragma once

#include "hand_pose.pb.h"
#include "wheel_arm_abs_vel/VrRigidTeleopFrame.h"
#include "wheel_arm_abs_vel/rigid_teleop/ros_geometry.h"
#include <stdexcept>

namespace rigid_teleop {
using Event = protos::LejuHandPoseEvent;
using Frame = wheel_arm_abs_vel::VrRigidTeleopFrame;

template <class V> Vec robotAxes(const V& v) { return {-v.z(), -v.x(), v.y()}; }

inline bool tryQuestPose(const Event::Pose& pose, int i, Frame& out) {
  Sample s;
  s.p = robotAxes(pose.position());
  const auto& q = pose.quaternion();
  s.q = Quat(q.w(), -q.z(), -q.x(), q.y());
  if (!validPose(s)) return false;
  s.q.normalize();  // Normalize once at the floating-point wire boundary.
  out.pose[i] = writePose(s);
  return true;
}

inline void questPose(const Event::Pose& pose, int i, Frame& out) {
  if (!tryQuestPose(pose, i, out)) throw std::invalid_argument("invalid Quest pose");
}

inline void decodeQuest(const Event& event, int64_t received, Frame& out) {
  out.receive_time_ns = received;
  out.header.frame_id = "vr_tracking_robot_axes";
  const auto& l = event.left_joystick();
  const auto& r = event.right_joystick();
  auto& b = out.buttons;
  b.left_x=l.x(); b.left_y=l.y(); b.left_trigger=l.trigger(); b.left_grip=l.grip();
  b.right_x=r.x(); b.right_y=r.y(); b.right_trigger=r.trigger(); b.right_grip=r.grip();
  b.left_first_button_pressed=l.firstbuttonpressed(); b.left_second_button_pressed=l.secondbuttonpressed();
  b.right_first_button_pressed=r.firstbuttonpressed(); b.right_second_button_pressed=r.secondbuttonpressed();
  b.left_first_button_touched=l.firstbuttontouched(); b.left_second_button_touched=l.secondbuttontouched();
  b.right_first_button_touched=r.firstbuttontouched(); b.right_second_button_touched=r.secondbuttontouched();
  for (float v : {b.left_x,b.left_y,b.right_x,b.right_y,b.left_trigger,b.right_trigger,b.left_grip,b.right_grip})
    if (!std::isfinite(v)) throw std::invalid_argument("invalid Quest joystick");
  if (!event.has_rigid_frame()) {
    if (event.poses_size() < 26 || event.timestamp() <= 0)
      throw std::invalid_argument("expected legacy Quest controller poses 4/5/25");
    out.legacy_quest = true;
    out.pose_time_ns = event.timestamp() * 1000000LL;
    constexpr int index[] = {4,5,25};
    // Legacy Quest 3 APK populates IsDataHighConfidence from OVR body/hand confidence,
    // which regularly drops to false while controller poses 4/5/25 remain live and valid.
    // Validate each pose directly instead; during bare hand-tracking, mark arms invalid
    // so the robot holds cleanly without tearing down the UDP stream.
    for (int i=0;i<3;++i) {
      if (event.ishandtracking() && i < 2) {
        out.pose_valid[i] = false;
        continue;
      }
      out.pose_valid[i] = tryQuestPose(event.poses(index[i]), i, out);
    }
    return;
  }
  const auto& f = event.rigid_frame();
  if (f.pose_space()!=Event::CONTROLLER_POSE_GRIP || event.ishandtracking() || event.poses_size() ||
      (f.pose_time_domain()!=Event::POSE_TIME_PREDICTED_DISPLAY && f.pose_time_domain()!=Event::POSE_TIME_MONOTONIC_NOW) ||
      f.pose_time_ns()<=0 || f.send_time_ns()<=0 || !std::isfinite(f.nominal_rate_hz()) || f.nominal_rate_hz()<=0)
    throw std::invalid_argument("invalid Quest rigid space, payload or clock");
  out.pose_time_ns=f.pose_time_ns(); out.send_time_ns=f.send_time_ns(); out.pose_time_domain=f.pose_time_domain();
  out.frame_seq=f.frame_seq(); out.tracking_epoch=f.tracking_epoch(); out.nominal_rate_hz=f.nominal_rate_hz();
  const Event::RigidDeviceState* states[] = {&f.left_controller(), &f.right_controller(), &f.hmd()};
  for (int i=0;i<3;++i) {
    const auto& state=*states[i];
    out.pose_valid[i]=state.pose_valid(); out.twist_valid[i]=state.velocity_valid();
    if (state.pose_valid()) questPose(state.pose(),i,out);
    if (state.velocity_valid()) {
      const Vec v=robotAxes(state.linear_velocity()), w=robotAxes(state.angular_velocity());
      if (!v.allFinite() || !w.allFinite()) throw std::invalid_argument("invalid Quest twist");
      setXyz(out.twist[i].linear,v); setXyz(out.twist[i].angular,w);
    }
  }
}
} // namespace rigid_teleop
