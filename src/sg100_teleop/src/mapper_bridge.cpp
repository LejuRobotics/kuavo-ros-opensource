#include <ros/ros.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <std_msgs/Float32MultiArray.h>
#include <cmath>

// Translation only: dev's driver owns the sole SG100HandBridge, its services,
// command filtering and hardware safety. Never instantiate a second bridge.
class MapperTriggerForwarder {
 public:
  explicit MapperTriggerForwarder(ros::NodeHandle& nh)
      : pub_(nh.advertise<std_msgs::Float32MultiArray>("/sg100/trigger", 1)) {
    sub_ = nh.subscribe("/sg100/mapper_triggers", 1,
        &MapperTriggerForwarder::receive, this, ros::TransportHints().tcpNoDelay());
  }
 private:
  void revoke() {
    std_msgs::Float32MultiArray msg;  // dev contract: empty means input lost
    pub_.publish(msg);
  }
  void receive(const geometry_msgs::Vector3Stamped::ConstPtr& msg) {
    const auto& v = msg->vector;
    if (v.z != 1.0 || !std::isfinite(v.x) || !std::isfinite(v.y) ||
        v.x < 0 || v.x > 1 || v.y < 0 || v.y > 1) {
      revoke();
      return;
    }
    // A late or repeated stamp is one dropped sample. Publishing empty here
    // clears /sg100/trigger and freezes the hand even while IK is still sending
    // a valid trigger on that same topic.
    const double age = (ros::Time::now() - msg->header.stamp).toSec();
    if (msg->header.stamp.isZero() || age < -0.05 || age > 0.15 ||
        msg->header.stamp <= last_stamp_) {
      return;
    }
    last_stamp_ = msg->header.stamp;
    std_msgs::Float32MultiArray out;
    out.data = {static_cast<float>(v.x), static_cast<float>(v.y)};
    pub_.publish(out);
  }
  ros::Publisher pub_;
  ros::Subscriber sub_;
  ros::Time last_stamp_;
};
int main(int argc, char** argv) {
  ros::init(argc, argv, "sg100_mapper_bridge");
  ros::NodeHandle nh;
  MapperTriggerForwarder forwarder(nh);
  ros::spin();
  return 0;
}
