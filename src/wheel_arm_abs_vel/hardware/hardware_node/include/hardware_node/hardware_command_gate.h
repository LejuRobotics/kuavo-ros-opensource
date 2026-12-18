#pragma once
#include <atomic>
#include <mutex>

namespace HighlyDynamic {
// Stop is one-way for a node instance. A lease covers a complete driver access;
// teardown drains accepted leases before destroying the driver. Recursive use
// supports ROS callbacks that reuse another guarded callback on the same thread.
class HardwareCommandGate {
 public:
  using Lock = std::unique_lock<std::recursive_mutex>;
  void requestStop() { stopping_.store(true); }
  bool stopping() const { return stopping_.load(); }
  Lock enter() {
    Lock lock(mutex_);
    if (stopping()) lock.unlock();
    return lock;
  }
  Lock drain() {
    requestStop();
    return Lock(mutex_);
  }
 private:
  std::atomic<bool> stopping_{false};
  std::recursive_mutex mutex_;
};
}  // namespace HighlyDynamic
