// Real ROS smoke: diagnostic backpressure must not block producer/control channels.
#include "humanoid_interface/common/TopicLogger.h"
#include <cassert>
#include <chrono>
#include <iostream>
#include <atomic>

int main(int argc, char** argv) {
  ros::init(argc, argv, "diagnostic_logger_smoke");
  ros::NodeHandle nh;
  std::atomic<int> numeric{0}, control{0}, events{0};
  auto numbers = nh.subscribe<std_msgs::Float64MultiArray>("/monitor/diagnostic_probe", 100,
      [&](const std_msgs::Float64MultiArray::ConstPtr& msg) {
        assert(msg->data.size()==3 && msg->data[1]==2. && msg->data[2]==3.); ++numeric;
      });
  auto controls = nh.subscribe<std_msgs::Float64MultiArray>("/humanoid/mpc/arm_control_mode", 10,
      [&](const std_msgs::Float64MultiArray::ConstPtr& msg) { assert(msg->data[0]==2.); ++control; });
  auto event_sub = nh.subscribe<std_msgs::String>("/monitor/critical_probe", 10,
      [&](const std_msgs::String::ConstPtr& msg) { assert(msg->data=="fault"); ++events; });
  ros::AsyncSpinner spinner(2); spinner.start();
  ocs2::humanoid::TopicLogger logger(nh);
  logger.startAsync();
  logger.startAsync(); // idempotent start
  const auto deadline = ros::WallTime::now()+ros::WallDuration(5.);
  while ((numeric==0 || control==0 || events==0) && ros::WallTime::now()<deadline) {
    logger.publishVector("/monitor/diagnostic_probe", std::vector<double>{1.,2.,3.});
    logger.publishVector("/humanoid/mpc/arm_control_mode", std::vector<double>{2.});
    logger.publishText("/monitor/critical_probe", "fault");
    ros::WallDuration(.02).sleep();
  }
  assert(numeric>0 && control>0 && events>0);
  auto began = std::chrono::steady_clock::now();
  for (int i=0;i<100000;++i)
    logger.publishVector("/monitor/diagnostic_probe", std::vector<double>{double(i),2.,3.});
  auto producer = std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count();
  assert(logger.asyncDropped()>0); // bounded queue reports lost ordinary samples
  assert(producer<2.); // intentionally loose: never wait for the ROS subscriber
  const int old_control=control.load(), old_events=events.load();
  for(int i=0;i<5;++i) {
    logger.publishVector("/humanoid/mpc/arm_control_mode", std::vector<double>{2.});
    logger.publishText("/monitor/critical_probe", "fault");
    ros::WallDuration(.02).sleep();
  }
  assert(control.load()>old_control && events.load()>old_events);
  logger.stopAsync(); logger.stopAsync();
  std::cout << "producer_seconds=" << producer << " dropped=" << logger.asyncDropped()
            << " control=" << control << " events=" << events << std::endl;
  spinner.stop();
}
