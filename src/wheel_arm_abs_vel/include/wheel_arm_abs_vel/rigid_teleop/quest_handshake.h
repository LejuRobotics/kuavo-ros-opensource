#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <string>

namespace rigid_teleop {

constexpr size_t kQrt1SessionIdBytes = 16;

// Quest 3 APK matches RobotDescription.robot_version against legacy 2-digit robot IDs
// (e.g. 62, 63, 52, 45; matching leju::robot_version::load_legacy_version()).
// Passing extended deployment IDs like 400062 prevents the Quest app from recognizing
// the robot wakeup beacon and forces a manual VR app restart.
inline int normalizeBroadcastRobotVersion(int configured_version) {
  if (configured_version >= 1000) {
    const int legacy = configured_version % 100;
    if (legacy > 0) return legacy;
  }
  return configured_version > 0 ? configured_version : 62;
}

inline bool shouldSkipBroadcastInterface(const std::string& ifname) {
  if (ifname.empty() || ifname == "lo" || ifname == "mate") return true;
  if (ifname.rfind("docker", 0) == 0 ||
      ifname.rfind("br-", 0) == 0 ||
      ifname.rfind("veth", 0) == 0 ||
      ifname.rfind("virbr", 0) == 0 ||
      ifname.rfind("tailscale", 0) == 0) {
    return true;
  }
  return false;
}

enum class QuestProtocolMode { kAuto, kQrt1, kLegacy };

struct HandshakeActions {
  bool send_beacon{false};
  bool send_hi{false};
  bool send_qrt1_hello{false};
  bool rotated_session{false};
};

// Pure state machine governing Quest 3 QRT1 / legacy auto-reconnect without
// spamming "hi" over active QRT1 negotiation or scrambling session_id while
// Quest finishes waking native 120 Hz OpenXR routes (waiting_native_120hz_routes).
class QuestHandshakePolicy {
 public:
  static constexpr int64_t kHelloRetryNs = 500'000'000LL;
  static constexpr int64_t kBeaconRetryNs = 1'000'000'000LL;
  static constexpr int64_t kSessionRotateTimeoutNs = 5'000'000'000LL;
  static constexpr int64_t kQrt1SilenceFallbackNs = 5'000'000'000LL;
  static constexpr int64_t kHiAckBackoffNs = 2'000'000'000LL;
  static constexpr int64_t kAdoptLiveSessionDelayNs = 150'000'000LL;

  explicit QuestHandshakePolicy(QuestProtocolMode configured = QuestProtocolMode::kAuto)
      : configured_mode_(configured), mode_(configured) {}

  void initSession(const std::array<uint8_t, kQrt1SessionIdBytes>& id, int64_t now_ns) {
    session_id_ = id;
    has_prev_session_ = false;
    prev_session_id_.fill(0);
    session_started_ns_ = now_ns;
    next_hello_ns_ = now_ns;
    next_beacon_ns_ = now_ns;
    next_hi_ns_ = now_ns;
    last_qrt1_rx_ns_ = 0;
    last_hi_ack_ns_ = 0;
    mismatch_first_ns_ = 0;
    mode_ = configured_mode_;
    has_stream_ = false;
    stream_id_.fill(0);
  }

  void onDisconnected(const std::array<uint8_t, kQrt1SessionIdBytes>& fresh_id, int64_t now_ns) {
    prev_session_id_ = session_id_;
    has_prev_session_ = true;
    session_id_ = fresh_id;
    session_started_ns_ = now_ns;
    next_hello_ns_ = now_ns;
    next_beacon_ns_ = now_ns;
    next_hi_ns_ = now_ns;
    last_qrt1_rx_ns_ = 0;
    last_hi_ack_ns_ = 0;
    mismatch_first_ns_ = 0;
    mode_ = configured_mode_;
    has_stream_ = false;
    stream_id_.fill(0);
  }

  void onHiAckReceived(int64_t now_ns) {
    last_hi_ack_ns_ = now_ns;
    if (next_hi_ns_ < now_ns + kHiAckBackoffNs) {
      next_hi_ns_ = now_ns + kHiAckBackoffNs;
    }
  }

  void onQrt1PacketSeen(int64_t now_ns) {
    last_qrt1_rx_ns_ = now_ns;
  }

  bool matchesCurrentOrPreviousSession(const void* data, size_t len, bool* matched_previous = nullptr) const {
    if (len != kQrt1SessionIdBytes || data == nullptr) return false;
    if (std::memcmp(data, session_id_.data(), kQrt1SessionIdBytes) == 0) {
      if (matched_previous) *matched_previous = false;
      return true;
    }
    if (has_prev_session_ && std::memcmp(data, prev_session_id_.data(), kQrt1SessionIdBytes) == 0) {
      if (matched_previous) *matched_previous = true;
      return true;
    }
    return false;
  }

  // Promote a delayed HelloAck that matched our immediately-preceding session_id.
  bool acceptHelloAck(const void* sess_data, size_t sess_len,
                      const void* stream_data, size_t stream_len,
                      int64_t now_ns) {
    if (stream_len != kQrt1SessionIdBytes || stream_data == nullptr) return false;
    bool matched_prev = false;
    if (!matchesCurrentOrPreviousSession(sess_data, sess_len, &matched_prev)) return false;
    if (matched_prev) {
      session_id_ = prev_session_id_;
      has_prev_session_ = false;
      session_started_ns_ = now_ns;
    }
    if (has_stream_) {
      return std::memcmp(stream_data, stream_id_.data(), kQrt1SessionIdBytes) == 0;
    }
    std::memcpy(stream_id_.data(), stream_data, kQrt1SessionIdBytes);
    has_stream_ = true;
    mode_ = QuestProtocolMode::kQrt1;
    last_qrt1_rx_ns_ = now_ns;
    mismatch_first_ns_ = 0;
    return true;
  }

  bool canAdoptLiveMotion(int64_t now_ns) {
    if (has_stream_) return false;
    if (mismatch_first_ns_ == 0) {
      mismatch_first_ns_ = now_ns;
      return false;
    }
    return (now_ns - mismatch_first_ns_) >= kAdoptLiveSessionDelayNs;
  }

  // Seamlessly replace stream_id if Quest replies to a mid-stream stall probe with a fresh stream_id
  // on the current (or immediately-preceding) session_id, avoiding a full timeout/disconnect cycle.
  bool adoptStreamOnCurrentSession(const void* sess_data, size_t sess_len,
                                   const void* stream_data, size_t stream_len,
                                   int64_t now_ns) {
    if (stream_len != kQrt1SessionIdBytes || stream_data == nullptr) return false;
    bool matched_prev = false;
    if (!matchesCurrentOrPreviousSession(sess_data, sess_len, &matched_prev)) return false;
    if (matched_prev) {
      session_id_ = prev_session_id_;
      has_prev_session_ = false;
      session_started_ns_ = now_ns;
    }
    std::memcpy(stream_id_.data(), stream_data, kQrt1SessionIdBytes);
    has_stream_ = true;
    mode_ = QuestProtocolMode::kQrt1;
    last_qrt1_rx_ns_ = now_ns;
    mismatch_first_ns_ = 0;
    return true;
  }

  bool adoptLiveSession(const void* sess_data, size_t sess_len,
                        const void* stream_data, size_t stream_len,
                        int64_t now_ns) {
    if (sess_len != kQrt1SessionIdBytes || stream_len != kQrt1SessionIdBytes ||
        sess_data == nullptr || stream_data == nullptr) {
      return false;
    }
    std::memcpy(session_id_.data(), sess_data, kQrt1SessionIdBytes);
    std::memcpy(stream_id_.data(), stream_data, kQrt1SessionIdBytes);
    has_prev_session_ = false;
    has_stream_ = true;
    mode_ = QuestProtocolMode::kQrt1;
    session_started_ns_ = now_ns;
    last_qrt1_rx_ns_ = now_ns;
    mismatch_first_ns_ = 0;
    return true;
  }

  template <class IdGenerator>
  HandshakeActions pollWaiting(int64_t now_ns, IdGenerator&& next_id) {
    HandshakeActions act;
    if (has_stream_) return act;

    // Rotate session_id ONLY after full 5-second hello timeout (matching canonical Qrt1Session),
    // never on individual waiting_native_120hz_routes rejects.
    if (configured_mode_ != QuestProtocolMode::kLegacy &&
        session_started_ns_ > 0 &&
        (now_ns - session_started_ns_) >= kSessionRotateTimeoutNs) {
      prev_session_id_ = session_id_;
      has_prev_session_ = true;
      session_id_ = next_id();
      session_started_ns_ = now_ns;
      act.rotated_session = true;
    }

    if (now_ns >= next_beacon_ns_) {
      act.send_beacon = true;
      next_beacon_ns_ = now_ns + kBeaconRetryNs;
    }

    const bool qrt1_recently_active =
        (last_qrt1_rx_ns_ > 0) && ((now_ns - last_qrt1_rx_ns_) < kQrt1SilenceFallbackNs);

    if (configured_mode_ != QuestProtocolMode::kQrt1 && !qrt1_recently_active && now_ns >= next_hi_ns_) {
      act.send_hi = true;
      const int64_t hi_period = (last_hi_ack_ns_ > 0 && (now_ns - last_hi_ack_ns_) < kQrt1SilenceFallbackNs)
                                    ? kHiAckBackoffNs
                                    : kHelloRetryNs;
      next_hi_ns_ = now_ns + hi_period;
    }

    if (configured_mode_ != QuestProtocolMode::kLegacy && now_ns >= next_hello_ns_) {
      act.send_qrt1_hello = true;
      next_hello_ns_ = now_ns + kHelloRetryNs;
    }

    return act;
  }

  int64_t nextWakeDeadlineNs(int64_t now_ns) const {
    int64_t d = next_beacon_ns_;
    if (configured_mode_ != QuestProtocolMode::kLegacy) {
      if (next_hello_ns_ < d) d = next_hello_ns_;
      if (session_started_ns_ > 0) {
        const int64_t rot = session_started_ns_ + kSessionRotateTimeoutNs;
        if (rot < d) d = rot;
      }
    }
    const bool qrt1_recently_active =
        (last_qrt1_rx_ns_ > 0) && ((now_ns - last_qrt1_rx_ns_) < kQrt1SilenceFallbackNs);
    if (configured_mode_ != QuestProtocolMode::kQrt1) {
      if (!qrt1_recently_active) {
        if (next_hi_ns_ < d) d = next_hi_ns_;
      } else {
        const int64_t fallback = last_qrt1_rx_ns_ + kQrt1SilenceFallbackNs;
        if (fallback < d) d = fallback;
      }
    }
    return d;
  }

  void setLegacyActive() {
    mode_ = QuestProtocolMode::kLegacy;
    has_stream_ = false;
  }

  void setNextHelloNs(int64_t t_ns) { next_hello_ns_ = t_ns; }
  bool hasStream() const { return has_stream_; }
  QuestProtocolMode mode() const { return mode_; }
  QuestProtocolMode configuredMode() const { return configured_mode_; }
  const std::array<uint8_t, kQrt1SessionIdBytes>& sessionId() const { return session_id_; }
  const std::array<uint8_t, kQrt1SessionIdBytes>& streamId() const { return stream_id_; }

 private:
  QuestProtocolMode configured_mode_{QuestProtocolMode::kAuto};
  QuestProtocolMode mode_{QuestProtocolMode::kAuto};
  std::array<uint8_t, kQrt1SessionIdBytes> session_id_{};
  std::array<uint8_t, kQrt1SessionIdBytes> prev_session_id_{};
  std::array<uint8_t, kQrt1SessionIdBytes> stream_id_{};
  bool has_prev_session_{false};
  bool has_stream_{false};
  int64_t session_started_ns_{0};
  int64_t next_hello_ns_{0};
  int64_t next_beacon_ns_{0};
  int64_t next_hi_ns_{0};
  int64_t last_qrt1_rx_ns_{0};
  int64_t last_hi_ack_ns_{0};
  int64_t mismatch_first_ns_{0};
};

}  // namespace rigid_teleop
