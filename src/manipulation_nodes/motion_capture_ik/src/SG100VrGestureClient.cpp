#include "motion_capture_ik/SG100VrGestureClient.h"

#include <utility>
#include <cmath>

#include <std_msgs/Float32MultiArray.h>
#include <kuavo_msgs/SG100StepGesture.h>

#include "motion_capture_ik/SG100HandBridge.h"

namespace HighlyDynamic {

SG100VrGestureClient::SG100VrGestureClient(ros::NodeHandle& nh, SG100VrInput vr)
    : nh_(nh), vr_(std::move(vr)) {}

SG100VrGestureClient::~SG100VrGestureClient() { stop(); }

bool SG100VrGestureClient::vrInputReady() const {
  return vr_.fresh && vr_.fresh() && vr_.left_trigger && vr_.right_trigger;
}

void SG100VrGestureClient::stop() {
  stop_.store(true);
  if (thread_.joinable()) {
    thread_.join();
  }
}

void SG100VrGestureClient::start() {
  nh_.param("/sg100/test_profile", test_profile_, false);
  trigger_pub_ = nh_.advertise<std_msgs::Float32MultiArray>(kSg100TriggerTopic, 10);
  step_client_ = nh_.serviceClient<kuavo_msgs::SG100StepGesture>("/sg100/vr_step_gesture");
  stop_.store(false);
  thread_ = std::thread(&SG100VrGestureClient::loop, this);
  ROS_INFO("[SG100VrGestureClient] publishing %s, stepping via /sg100/vr_step_gesture; "
           "%s", kSg100TriggerTopic, test_profile_ ? "X+A/B: 0.3 s" : "Y+A/B: 0.8 s; press Y to lock/unlock");
}

void SG100VrGestureClient::loop() {
  ros::WallRate rate(30.0);
  bool had_fresh_input = false;
  while (!stop_.load() && ros::ok()) {
    if (!vrInputReady()) {
      if (had_fresh_input) {
        trigger_pub_.publish(std_msgs::Float32MultiArray{});
        ROS_WARN("[SG100VrGestureClient] VR input stale; pausing commands, last target held");
      }
      had_fresh_input = false;
      pending_dir_ = 0;
      debounce_ = true;
      rate.sleep();
      continue;
    }
    std_msgs::Float32MultiArray trigger;
    trigger.data.resize(2);
    trigger.data[0] = vr_.left_trigger();
    trigger.data[1] = vr_.right_trigger();
    if (!std::isfinite(trigger.data[0]) || !std::isfinite(trigger.data[1])) {
      trigger_pub_.publish(std_msgs::Float32MultiArray{});
      had_fresh_input = false;
      pending_dir_ = 0;
      debounce_ = true;
      ROS_WARN_THROTTLE(1.0, "[SG100VrGestureClient] invalid trigger; pausing commands");
      rate.sleep();
      continue;
    }
    // 与 Drake 绝对式一致：左手 Y 按下沿锁定当前扳机，再按一次解除。
    // 锁定期间不再切手势，并继续发布按下瞬间的值，避免松手。
    const bool y_pressed = !test_profile_ && vr_.left_second_pressed && vr_.left_second_pressed();
    if (y_pressed && !y_pressed_last_) {
      finger_locked_ = !finger_locked_;
      pending_dir_ = 0;
      debounce_ = true;
      if (finger_locked_) {
        frozen_left_ = std::max(0.f, std::min(1.f, static_cast<float>(trigger.data[0])));
        frozen_right_ = std::max(0.f, std::min(1.f, static_cast<float>(trigger.data[1])));
      }
      ROS_INFO("[SG100VrGestureClient] Button Y is pressed. SG100 finger lock: %s",
               finger_locked_ ? "ON" : "OFF");
    }
    y_pressed_last_ = y_pressed;
    if (finger_locked_) {
      trigger.data[0] = frozen_left_;
      trigger.data[1] = frozen_right_;
    }
    trigger_pub_.publish(trigger);
    had_fresh_input = true;
    if (!finger_locked_) {
      checkVrGestureSwitch();
    }
    rate.sleep();
  }
  if (had_fresh_input && ros::ok()) {
    trigger_pub_.publish(std_msgs::Float32MultiArray{});
  }
}

void SG100VrGestureClient::checkVrGestureSwitch() {
  if (!vrInputReady()) {
    return;
  }
  const ros::WallTime now = ros::WallTime::now();

  const bool x = vr_.left_first_touched();
  const bool y = vr_.left_second_touched();
  const bool a = vr_.right_first_touched();
  const bool b = vr_.right_second_touched();
  const bool pressed = vr_.left_first_pressed() || vr_.left_second_pressed() ||
                       vr_.right_first_pressed() || vr_.right_second_pressed();
  // Complete release is required after a switch or cancellation.
  if (!x && !y && !a && !b && !pressed) {
    pending_dir_ = 0;
    debounce_ = false;
    return;
  }
  const bool modifier = test_profile_ ? x : y;
  const bool other = test_profile_ ? y : x;
  if (other || pressed || (a && b) || !vr_.sticks_neutral()) {
    pending_dir_ = 0;
    debounce_ = true;
    return;
  }
  if (debounce_) return;
  if (!modifier || a == b) {
    pending_dir_ = 0;
    return;
  }
  const int direction = a ? 1 : -1;

  if (pending_dir_ != direction) {
    pending_dir_ = direction;
    pending_start_ = now;
    return;
  }

  if ((now - pending_start_).toSec() < (test_profile_ ? 0.3 : kConfirmDelaySec)) {
    return;
  }

  if (!step_client_.exists()) {
    ROS_WARN_THROTTLE(5.0,
                      "[SG100VrGestureClient] /sg100/vr_step_gesture not available "
                      "(hand node not up); gesture switch skipped");
    pending_dir_ = 0;
    return;
  }

  kuavo_msgs::SG100StepGesture srv;
  srv.request.direction = direction;
  srv.request.hand_side = 2;
  if (!step_client_.call(srv) || !srv.response.success) {
    ROS_WARN_THROTTLE(2.0, "[SG100VrGestureClient] step_gesture failed: %s",
                      srv.response.message.c_str());
    pending_dir_ = 0;
    return;
  }

  debounce_ = true;
  ROS_INFO("[SG100VrGestureClient] VR gesture switch %s -> id %d",
           direction > 0 ? "next" : "prev", srv.response.current_id);
}

}  // namespace HighlyDynamic
