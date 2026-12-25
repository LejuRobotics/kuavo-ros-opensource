#include "body_tracking_extended.pb.h"
#include <iostream>

// Produce a PICO v248 VRData packet (rigid_frame = 10) for the Python UDP adapter CTest.
int main() {
  VRData datagram;
  auto* f = datagram.mutable_rigid_frame();
  f->set_pose_time_ns(1234567);
  f->set_send_time_ns(987654);
  f->set_pose_time_domain(POSE_TIME_PREDICTED_DISPLAY);
  f->set_pose_space(CONTROLLER_POSE_GRIP);
  f->set_frame_seq(13);
  f->set_tracking_epoch(3);
  f->set_nominal_rate_hz(90.);
  f->set_sync_sequence(13);
  for (auto* s : {f->mutable_left_controller(), f->mutable_right_controller(), f->mutable_hmd()}) {
    s->set_pose_valid(true);
    s->set_velocity_valid(true);
    s->mutable_pose()->set_rot_qw(1.);
    s->mutable_pose()->set_pos_z(-.5);
    s->mutable_angular_velocity()->set_x(-.2);
  }
  f->mutable_left_controller()->set_pose_valid(false);
  f->mutable_hmd()->set_velocity_valid(false);

  auto* c = datagram.mutable_controller()->mutable_controllers();
  auto* left = c->mutable_left();
  left->set_primary_button(true);
  left->set_trigger_value(0.9);
  left->set_input_generation(13);
  left->set_input_valid(true);
  left->add_thumbstick(0.5);
  left->add_thumbstick(-0.5);

  auto* right = c->mutable_right();
  right->set_primary_touch(true);
  right->set_trigger_value(0.4);
  right->set_input_generation(13);
  right->set_input_valid(true);
  right->add_thumbstick(0.25);
  right->add_thumbstick(-0.25);

  return datagram.SerializeToOstream(&std::cout) ? 0 : 1;
}
