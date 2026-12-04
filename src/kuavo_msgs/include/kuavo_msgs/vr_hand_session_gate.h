#pragma once
#include <mutex>
#include <string>
#include <unordered_set>

namespace kuavo {
// Serializes source selection AND target-cache submission with the handover ACK.
// submit() must only cache targets; never wait for CAN or mechanical completion.
class VrHandSessionGate {
 public:
  bool set(const std::string& session, bool enabled, std::string& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (session.empty()) { message = "empty VR session"; return false; }
    if (!active_.empty() && active_ != session) {
      message = "another VR session owns the hand"; return false;
    }
    if (enabled && revoked_.count(session)) {
      message = "VR session already revoked"; return false;
    }
    if (!enabled) revoked_.insert(session);
    active_ = enabled ? session : std::string();
    message = enabled ? "VR hand session enabled" : "VR hand session revoked";
    return true;
  }

  template <typename Submit>
  bool submit(const std::string& session, Submit submit_target) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (session != active_) return false;
    submit_target();
    return true;
  }

 private:
  std::mutex mutex_;
  std::unordered_set<std::string> revoked_;
  std::string active_;  // Empty: ordinary commands only. Never emit a zero target.
};
}  // namespace kuavo
