#pragma once

#include <cstddef>
#include <cstdint>
#include <cmath>
#include <mutex>
#include <nav_msgs/Odometry.h>

namespace humanoid_controller
{

// Localization is a state observation, not an event stream. Keep at most one
// observation, including while RL is not consuming localization.
class LatestLocalizationBuffer
{
public:
  struct Statistics
  {
    uint64_t received{0};
    uint64_t replaced{0};
    uint64_t rejected{0};
    uint64_t clock_resets{0};
    size_t pending{0};
  };

  void push(const nav_msgs::Odometry::ConstPtr& message)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const ros::Time now = ros::Time::now();
    observeClock(now);
    ++statistics_.received;
    if (!message || !validOrientation(message->pose.pose.orientation) || !fresh(message->header.stamp, now) ||
        message->header.stamp <= newest_stamp_)
    {
      ++statistics_.rejected;
      return;
    }
    newest_stamp_ = message->header.stamp;
    if (latest_)
      ++statistics_.replaced;
    latest_ = message;
  }

  nav_msgs::Odometry::ConstPtr take()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const ros::Time now = ros::Time::now();
    observeClock(now);
    nav_msgs::Odometry::ConstPtr result;
    result.swap(latest_);
    // Recheck age: a sample can expire while the consumer is paused.
    if (result && !fresh(result->header.stamp, now))
    {
      ++statistics_.rejected;
      result.reset();
    }
    return result;
  }

  size_t reset()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const ros::Time now = ros::Time::now();
    const size_t discarded = latest_ ? 1 : 0;
    latest_.reset();
    // Also reject pre-reset samples still in flight in the ROS callback queue.
    reset_stamp_ = newest_stamp_ = last_clock_ = now;
    return discarded;
  }

  Statistics statistics() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    Statistics result = statistics_;
    result.pending = latest_ ? 1 : 0;
    return result;
  }

private:
  static bool validOrientation(const geometry_msgs::Quaternion& quaternion)
  {
    const double norm_squared = quaternion.w * quaternion.w + quaternion.x * quaternion.x +
                                quaternion.y * quaternion.y + quaternion.z * quaternion.z;
    return std::isfinite(norm_squared) && std::abs(norm_squared - 1.0) <= 0.01;
  }

  bool fresh(const ros::Time& stamp, const ros::Time& now) const
  {
    // Both timestamps use ROS time; never compare with the hardware sensor clock.
    return !stamp.isZero() && stamp > reset_stamp_ && stamp <= now &&
           (now - stamp).toSec() <= 0.5;
  }

  void observeClock(const ros::Time& now)
  {
    if (now < last_clock_)
    {
      latest_.reset();
      reset_stamp_ = newest_stamp_ = ros::Time();
      ++statistics_.clock_resets;
    }
    last_clock_ = now;
  }

  mutable std::mutex mutex_;
  nav_msgs::Odometry::ConstPtr latest_;
  ros::Time reset_stamp_, newest_stamp_, last_clock_;
  Statistics statistics_;
};

}  // namespace humanoid_controller
