#include "wheel_arm_abs_vel/rigid_teleop/quest_dds_frame.h"
#include "wheel_arm_abs_vel/rigid_teleop/quest_frame.h"
#include "wheel_arm_abs_vel/rigid_teleop/quest_handshake.h"
#include "wheel_arm_abs_vel/VrHapticEvent.h"
#include "quest_teleop.pb.h"
#include "robot_info.pb.h"
#include <ros/ros.h>
#include <std_msgs/UInt8MultiArray.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <mutex>
#include <random>
#include <set>
#include <string>
#include <system_error>
#include <vector>

namespace {

constexpr char kQrt1Magic[4] = {'Q', 'R', 'T', '1'};
constexpr size_t kQrt1MagicBytes = 4;
constexpr size_t kQrt1IdBytes = rigid_teleop::kQrt1SessionIdBytes;
constexpr size_t kQrt1MaxDatagramBytes = 1200;
constexpr uint32_t kQrt1RequestedHz = 120;
constexpr int64_t kFastRehelloMinGapNs = 250'000'000LL;
constexpr int64_t kLegacyQrt1UpgradeProbeNs = 2'000'000'000LL;
constexpr int64_t kStreamTimeoutNs = 1'000'000'000LL;
constexpr int64_t kQrt1StreamTimeoutNs = 1'150'000'000LL;
constexpr int64_t kQrt1HeartbeatNs = 150'000'000LL;
constexpr int64_t kQrt1StallProbeNs = 180'000'000LL;
constexpr int64_t kQrt1StallProbeRetryNs = 100'000'000LL;
constexpr int64_t kQrt1MismatchFastResetNs = 120'000'000LL;
constexpr int64_t kQrt1HapticResendWindowNs = 1'500'000'000LL;
constexpr int64_t kDynamicRediscoverNs = 5'000'000'000LL;
constexpr const char* kCachedQuestPeerPath = "/var/tmp/kuavo_quest_last_peer_ip";

using ProtocolMode = rigid_teleop::QuestProtocolMode;

bool isLoopbackAddr(in_addr addr) {
  return ((ntohl(addr.s_addr) >> 24) & 0xFF) == 127;
}

bool loadCachedQuestPeer(in_addr* out) {
  if (!out) return false;
  std::ifstream in(kCachedQuestPeerPath);
  std::string ip;
  if (!in || !(in >> ip) || ip.empty()) return false;
  in_addr parsed{};
  if (inet_pton(AF_INET, ip.c_str(), &parsed) != 1 || isLoopbackAddr(parsed)) return false;
  *out = parsed;
  return true;
}

void saveCachedQuestPeer(in_addr addr, int port) {
  if (port != 10019 || isLoopbackAddr(addr)) return;
  char buf[INET_ADDRSTRLEN]{};
  if (!inet_ntop(AF_INET, &addr, buf, sizeof(buf))) return;
  const std::string tmp_path = std::string(kCachedQuestPeerPath) + ".tmp";
  std::ofstream out(tmp_path, std::ios::trunc);
  if (!out) return;
  out << buf << "\n";
  out.close();
  ::rename(tmp_path.c_str(), kCachedQuestPeerPath);
}

int checked(int result, const char* operation) {
  if (result < 0) throw std::system_error(errno, std::generic_category(), operation);
  return result;
}

sockaddr_in endpoint(in_addr address, int port) {
  sockaddr_in ep{};
  ep.sin_family = AF_INET;
  ep.sin_addr = address;
  ep.sin_port = htons(port);
  return ep;
}

std::array<uint8_t, kQrt1IdBytes> randomId16() {
  std::array<uint8_t, kQrt1IdBytes> out{};
  std::random_device rd;
  for (size_t i = 0; i < out.size(); i += 4) {
    const uint32_t val = rd();
    const size_t n = std::min<size_t>(4, out.size() - i);
    std::memcpy(out.data() + i, &val, n);
  }
  return out;
}

std::vector<uint8_t> encodeQrt1Datagram(const leju::teleop::v1::Datagram& msg) {
  const std::string body = msg.SerializeAsString();
  if (kQrt1MagicBytes + body.size() > kQrt1MaxDatagramBytes) return {};
  std::vector<uint8_t> out(kQrt1MagicBytes + body.size());
  std::memcpy(out.data(), kQrt1Magic, kQrt1MagicBytes);
  std::memcpy(out.data() + kQrt1MagicBytes, body.data(), body.size());
  return out;
}

std::vector<uint8_t> encodeQrt1Hello(const std::array<uint8_t, kQrt1IdBytes>& session_id) {
  leju::teleop::v1::Datagram msg;
  msg.set_version(1);
  msg.set_session_id(session_id.data(), session_id.size());
  msg.mutable_hello()->set_requested_hz(kQrt1RequestedHz);
  return encodeQrt1Datagram(msg);
}

std::vector<uint8_t> encodeQrt1ReceiverStatus(
    const std::array<uint8_t, kQrt1IdBytes>& session_id,
    const std::array<uint8_t, kQrt1IdBytes>& stream_id,
    bool has_stream,
    uint64_t last_tx_seq,
    const leju::teleop::v1::HapticCommand* haptic = nullptr) {
  leju::teleop::v1::Datagram msg;
  msg.set_version(1);
  msg.set_session_id(session_id.data(), session_id.size());
  if (has_stream) msg.set_stream_id(stream_id.data(), stream_id.size());
  auto* status = msg.mutable_receiver_status();
  status->set_last_tx_seq(last_tx_seq);
  // QRT1 V1 requires takeover_active=false; true closes the Quest stream.
  status->set_takeover_active(false);
  if (haptic != nullptr && haptic->event_seq() > 0) {
    *status->mutable_haptic() = *haptic;
  }
  return encodeQrt1Datagram(msg);
}

rigid_teleop::QuestDdsDeviceState extractQrt1Device(const leju::teleop::v1::DeviceState& src) {
  rigid_teleop::QuestDdsDeviceState dst;
  dst.source = static_cast<uint8_t>(src.source());
  dst.selection = static_cast<uint8_t>(src.selection());
  dst.active = src.active();
  dst.locate_result = src.locate_result();
  dst.location_flags = src.location_flags();
  dst.velocity_flags = src.velocity_flags();
  // Accept OpenXR VALID orientation+position (bits 0x3) when the sender marks pose_valid,
  // allowing IMU-fused pose across brief chest-HMD optical FOV edge excursions.
  const bool pose_flags_ok = src.active() && src.locate_result() == 0 && (src.location_flags() & 3ULL) == 3ULL;
  const bool vel_flags_ok = src.active() && src.locate_result() == 0 && (src.velocity_flags() & 3ULL) == 3ULL;
  dst.pose_valid = src.pose_valid() && pose_flags_ok && src.has_position() && src.has_orientation();
  dst.velocity_valid = src.velocity_valid() && vel_flags_ok && src.has_linear_velocity() && src.has_angular_velocity();
  if (src.has_position()) {
    dst.px = src.position().x();
    dst.py = src.position().y();
    dst.pz = src.position().z();
  }
  if (src.has_orientation()) {
    dst.qx = src.orientation().x();
    dst.qy = src.orientation().y();
    dst.qz = src.orientation().z();
    dst.qw = src.orientation().w();
  }
  if (src.has_linear_velocity()) {
    dst.vx = src.linear_velocity().x();
    dst.vy = src.linear_velocity().y();
    dst.vz = src.linear_velocity().z();
  }
  if (src.has_angular_velocity()) {
    dst.wx = src.angular_velocity().x();
    dst.wy = src.angular_velocity().y();
    dst.wz = src.angular_velocity().z();
  }
  return dst;
}

rigid_teleop::QuestDdsControllerInput extractQrt1Input(const leju::teleop::v1::ControllerInput& src) {
  rigid_teleop::QuestDdsControllerInput dst;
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

rigid_teleop::QuestDdsMotionSample extractQrt1Sample(const leju::teleop::v1::MotionFrame& src) {
  rigid_teleop::QuestDdsMotionSample out;
  out.sample_seq = src.sample_seq();
  out.tx_seq = src.tx_seq();
  out.pose_time_ns = src.pose_time_ns();
  out.query_end_ns = src.query_end_ns();
  out.send_time_ns = src.send_time_ns();
  out.xr_time = src.xr_time();
  out.sync_generation = src.sync_generation();
  out.tracking_epoch = src.tracking_epoch();
  out.reference_space = static_cast<uint8_t>(src.reference_space());
  out.hmd = extractQrt1Device(src.hmd());
  out.left_grip = extractQrt1Device(src.left_grip());
  out.right_grip = extractQrt1Device(src.right_grip());
  out.left_input = extractQrt1Input(src.left_input());
  out.right_input = extractQrt1Input(src.right_input());
  return out;
}

std::vector<in_addr> localBroadcastAddrs() {
  std::vector<in_addr> result;
  std::set<uint32_t> seen;
  struct ifaddrs* ifaddr = nullptr;
  if (getifaddrs(&ifaddr) == 0) {
    for (struct ifaddrs* ifa = ifaddr; ifa != nullptr; ifa = ifa->ifa_next) {
      if (!ifa->ifa_addr || ifa->ifa_addr->sa_family != AF_INET || !ifa->ifa_broadaddr) continue;
      const std::string name = ifa->ifa_name ? ifa->ifa_name : "";
      if (rigid_teleop::shouldSkipBroadcastInterface(name)) continue;
      const auto* bcast = reinterpret_cast<const sockaddr_in*>(ifa->ifa_broadaddr);
      if (bcast->sin_addr.s_addr != 0 && seen.insert(bcast->sin_addr.s_addr).second) {
        result.push_back(bcast->sin_addr);
      }
    }
    freeifaddrs(ifaddr);
  }
  if (result.empty()) result.push_back({INADDR_BROADCAST});
  return result;
}

bool isQrt1DiscoveryText(const char* buf, ssize_t n) {
  if (n <= 0) return false;
  const std::string text(buf, static_cast<size_t>(n));
  return text.rfind("My IP is: ", 0) == 0 && text.find(">>port>>10019>>end") != std::string::npos;
}

bool isPlausibleQuestDataReply(const char* buf, ssize_t n) {
  if (n <= 0) return false;
  if (n >= static_cast<ssize_t>(kQrt1MagicBytes) && std::memcmp(buf, kQrt1Magic, kQrt1MagicBytes) == 0) {
    return true;
  }
  if ((n == 2 && std::memcmp(buf, "hi", 2) == 0) ||
      (n == 16 && std::memcmp(buf, "Message received", 16) == 0)) {
    return true;
  }
  rigid_teleop::Event ev;
  return ev.ParseFromArray(buf, static_cast<int>(n));
}

in_addr discover(int fd, int broadcast_version, int quest_port) {
  int on = 1;
  checked(setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &on, sizeof(on)), "SO_BROADCAST");
  struct Listener {
    pollfd pfd;
    bool qrt1_port;
    bool is_data_fd;
  };
  std::vector<Listener> listeners;
  // Monitor data socket fd (UDP 15179) so an already-open Quest APK streaming or replying
  // to unicast/broadcast probes reconnects immediately without re-entering the VR app.
  listeners.push_back({{fd, POLLIN, 0}, false, true});
  auto bind_range = [&](int lo, int hi, bool qrt1_port) {
    for (int port = lo; port <= hi; ++port) {
      int sock = checked(socket(AF_INET, SOCK_DGRAM, 0), "discovery socket");
      int reuse = 1;
      setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
      auto ep = endpoint({INADDR_ANY}, port);
      if (bind(sock, reinterpret_cast<sockaddr*>(&ep), sizeof(ep)) == 0)
        listeners.push_back({{sock, POLLIN, 0}, qrt1_port, false});
      else
        close(sock);
    }
  };
  bind_range(11000, 11010, false);
  bind_range(11050, 11060, true);
  if (listeners.size() <= 1) {
    ROS_WARN("[QuestRigidMonitor] Discovery ports 11000-11010/11050-11060 busy; relying on data port probing & cached peer");
  }
  protos::RobotDescription info;
  info.set_robot_name("kuavo");
  info.set_robot_version(broadcast_version);
  const std::string packet = info.SerializeAsString();
  const auto bcasts = localBroadcastAddrs();
  in_addr cached_peer{};
  const bool has_cached = (quest_port == 10019) && loadCachedQuestPeer(&cached_peer);
  if (has_cached) {
    char cbuf[INET_ADDRSTRLEN]{};
    inet_ntop(AF_INET, &cached_peer, cbuf, sizeof(cbuf));
    ROS_INFO("[QuestRigidMonitor] Probing cached Quest peer %s:%d alongside LAN discovery (version=%d)",
             cbuf, quest_port, broadcast_version);
  }
  const auto probe_session = randomId16();
  const auto qrt1_probe = encodeQrt1Hello(probe_session);
  sockaddr_in source{};
  bool found = false;
  std::vector<pollfd> pfds(listeners.size());
  int64_t next_beacon_ns = 0;
  int64_t next_hello_ns = 0;
  while (ros::ok() && !found) {
    const int64_t now = rigid_teleop::hostTimeNs();
    std::vector<in_addr> beacon_targets = bcasts;
    if (has_cached) beacon_targets.push_back(cached_peer);
    if (now >= next_beacon_ns) {
      for (const auto& dst : beacon_targets) {
        for (int port = 11050; port <= 11060; ++port) {
          auto ep = endpoint(dst, port);
          ::sendto(fd, packet.data(), packet.size(), 0, reinterpret_cast<sockaddr*>(&ep), sizeof(ep));
        }
        auto dep = endpoint(dst, quest_port);
        ::sendto(fd, "hi", 2, 0, reinterpret_cast<sockaddr*>(&dep), sizeof(dep));
      }
      next_beacon_ns = now + rigid_teleop::QuestHandshakePolicy::kBeaconRetryNs;
    }
    if (now >= next_hello_ns && !qrt1_probe.empty()) {
      for (const auto& dst : beacon_targets) {
        auto dep = endpoint(dst, quest_port);
        ::sendto(fd, qrt1_probe.data(), qrt1_probe.size(), 0, reinterpret_cast<sockaddr*>(&dep), sizeof(dep));
      }
      next_hello_ns = now + rigid_teleop::QuestHandshakePolicy::kHelloRetryNs;
    }
    for (size_t i = 0; i < listeners.size(); ++i) pfds[i] = listeners[i].pfd;
    const int ready = poll(pfds.data(), pfds.size(), 250);
    if (ready > 0) {
      for (size_t i = 0; i < listeners.size(); ++i) {
        if (!(pfds[i].revents & POLLIN)) continue;
        char buf[2048];
        socklen_t length = sizeof(source);
        const ssize_t n = recvfrom(pfds[i].fd, buf, sizeof(buf), 0, reinterpret_cast<sockaddr*>(&source), &length);
        if (n <= 0 || isLoopbackAddr(source.sin_addr)) continue;
        if (listeners[i].is_data_fd) {
          if (!isPlausibleQuestDataReply(buf, n)) continue;
          found = true;
          break;
        }
        if (listeners[i].qrt1_port && !isQrt1DiscoveryText(buf, n)) continue;
        found = true;
        break;
      }
    }
  }
  for (const auto& item : listeners) {
    if (!item.is_data_fd) close(item.pfd.fd);
  }
  return source.sin_addr;
}

ProtocolMode parseProtocolMode(const std::string& raw) {
  if (raw == "qrt1" || raw == "QRT1") return ProtocolMode::kQrt1;
  if (raw == "legacy" || raw == "LEGACY") return ProtocolMode::kLegacy;
  return ProtocolMode::kAuto;
}

void sendDatagramBestEffort(int fd, const void* data, size_t len, const sockaddr_in& ep, const char* op) {
  const auto sent = ::sendto(fd, data, len, 0, reinterpret_cast<const sockaddr*>(&ep), sizeof(ep));
  if (sent < 0 && errno != EAGAIN && errno != ENETUNREACH && errno != EHOSTUNREACH)
    checked(static_cast<int>(sent), op);
}

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "quest_rigid_monitor");
  ros::NodeHandle nh, priv("~");
  auto pub = nh.advertise<rigid_teleop::Frame>("/wheel_arm/vr_rigid_frame", 1);
  auto joy = nh.advertise<kuavo_msgs::JoySticks>("/quest_joystick_data", 1);
  auto wrench_req_pub = nh.advertise<std_msgs::UInt8MultiArray>("/quest3/item_mass_force_request_raw", 4);
  const int fd = checked(socket(AF_INET, SOCK_DGRAM, 0), "Quest socket");
  const int local_port = priv.param("local_port", 15179);
  if (local_port > 0) {
    // UDP has no TIME_WAIT; omit SO_REUSEADDR so concurrent instances fall back to ephemeral port.
    auto local_ep = endpoint({INADDR_ANY}, local_port);
    if (bind(fd, reinterpret_cast<sockaddr*>(&local_ep), sizeof(local_ep)) != 0) {
      ROS_WARN("[QuestRigidMonitor] Local UDP port %d busy; using ephemeral port", local_port);
    }
  }
  const int robot_version = priv.param("robot_version", 62);
  const int broadcast_version = rigid_teleop::normalizeBroadcastRobotVersion(robot_version);
  const int port = priv.param("port", 10019);
  const auto peer = priv.param<std::string>("peer_ip", "");
  const bool dynamic_peer = peer.empty();
  in_addr address{};
  if (dynamic_peer) address = discover(fd, broadcast_version, port);
  else if (inet_pton(AF_INET, peer.c_str(), &address) != 1) throw std::invalid_argument("invalid Quest peer_ip");
  auto ep = endpoint(address, port);
  char peer_str[INET_ADDRSTRLEN]{};
  inet_ntop(AF_INET, &address, peer_str, sizeof(peer_str));

  // Separate broadcast-capable socket for 1 Hz legacy-version RobotDescription wakeup beacons
  // on UDP 11050..11060 so an already-open Quest APK automatically detects the restarted robot
  // and re-registers UDP 15170 without restarting or re-entering VR.
  const bool is_loopback_peer = isLoopbackAddr(address);
  int beacon_fd = -1;
  std::string robot_info_packet;
  if (!is_loopback_peer) {
    beacon_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (beacon_fd >= 0) {
      int on = 1;
      setsockopt(beacon_fd, SOL_SOCKET, SO_BROADCAST, &on, sizeof(on));
      protos::RobotDescription info;
      info.set_robot_name("kuavo");
      info.set_robot_version(broadcast_version);
      robot_info_packet = info.SerializeAsString();
      ROS_INFO("[QuestRigidMonitor] RobotDescription wakeup beacon ready (broadcast_version=%d, configured=%d)",
               broadcast_version, robot_version);
    }
  }
  int64_t last_beacon_sent_ns = 0;
  auto send_robot_wakeup_beacon = [&](int64_t now_ns) {
    if (beacon_fd < 0 || robot_info_packet.empty()) return;
    std::vector<in_addr> targets = localBroadcastAddrs();
    if (std::none_of(targets.begin(), targets.end(),
                     [&](const in_addr& a) { return a.s_addr == address.s_addr; })) {
      targets.push_back(address);
    }
    for (const auto& dst : targets) {
      for (int dport = 11050; dport <= 11060; ++dport) {
        auto dep = endpoint(dst, dport);
        ::sendto(beacon_fd, robot_info_packet.data(), robot_info_packet.size(), 0,
                 reinterpret_cast<const sockaddr*>(&dep), sizeof(dep));
      }
    }
    last_beacon_sent_ns = now_ns;
  };

  const ProtocolMode configured_mode = parseProtocolMode(priv.param<std::string>("protocol_mode", "auto"));
  rigid_teleop::QuestHandshakePolicy handshake(configured_mode);
  handshake.initSession(randomId16(), rigid_teleop::hostTimeNs());

  rigid_teleop::QuestDdsBridgeConfig qrt1_cfg;
  qrt1_cfg.nominal_rate_hz = 120.0;
  const double max_source_age_ms = priv.param("max_source_age_ms", 25.0);
  qrt1_cfg.max_source_age_ns = max_source_age_ms > 0.0 ? static_cast<int64_t>(max_source_age_ms * 1e6) : 0LL;
  qrt1_cfg.stream_reset_gap_ns = static_cast<int64_t>(std::max(0.0, priv.param("stream_reset_gap_s", 0.35)) * 1e9);
  qrt1_cfg.input_invalid_hold_ns = static_cast<int64_t>(std::max(0.0, priv.param("input_invalid_hold_s", 0.50)) * 1e9);
  rigid_teleop::QuestDdsBridgeAdapter qrt1_adapter(qrt1_cfg);

  ROS_INFO("[QuestRigidMonitor] Connecting to Quest UDP %s:%d (protocol=%s, broadcast_version=%d)",
           peer_str, port,
           configured_mode == ProtocolMode::kQrt1 ? "qrt1" : (configured_mode == ProtocolMode::kLegacy ? "legacy" : "auto"),
           broadcast_version);

  int wake_pipe[2]{-1, -1};
  checked(::pipe(wake_pipe), "haptic wakeup pipe");
  for (int pfd : wake_pipe) {
    const int flags = checked(::fcntl(pfd, F_GETFL, 0), "fcntl F_GETFL");
    checked(::fcntl(pfd, F_SETFL, flags | O_NONBLOCK), "fcntl F_SETFL");
  }

  std::mutex haptic_mtx;
  leju::teleop::v1::HapticCommand latest_haptic;
  uint64_t haptic_wire_seq = 0;
  int64_t latest_haptic_ns = 0;
  bool pending_haptic_push = false;

  auto haptic_sub = nh.subscribe<wheel_arm_abs_vel::VrHapticEvent>(
      "/wheel_arm/vr_haptic_event", 16,
      [&](const wheel_arm_abs_vel::VrHapticEvent::ConstPtr& ev) {
        if (!ev || ev->pattern == wheel_arm_abs_vel::VrHapticEvent::PATTERN_NONE) return;
        {
          std::lock_guard<std::mutex> lk(haptic_mtx);
          latest_haptic.set_event_seq(++haptic_wire_seq);
          latest_haptic.set_hand_mask(ev->hand_mask);
          latest_haptic.set_pattern(ev->pattern);
          latest_haptic.set_amplitude(std::clamp(ev->amplitude, 0.0f, 1.0f));
          latest_haptic.set_pulse_ms(ev->pulse_ms);
          latest_haptic.set_gap_ms(ev->gap_ms);
          latest_haptic.set_pulse_count(std::max<uint32_t>(1u, ev->pulse_count));
          latest_haptic.set_priority(ev->priority);
          latest_haptic.set_reason(ev->reason);
          latest_haptic_ns = rigid_teleop::hostTimeNs();
          pending_haptic_push = true;
        }
        const uint8_t wake_byte = 1;
        const ssize_t ignored = ::write(wake_pipe[1], &wake_byte, 1);
        (void)ignored;
      });
  ros::AsyncSpinner spinner(1);
  spinner.start();

  pollfd poll_fds[2]{{fd, POLLIN, 0}, {wake_pipe[0], POLLIN, 0}};
  bool stream = false;
  bool legacy_stream = false;
  int64_t last_accepted_ns = 0;

  float qrt1_nominal_hz = 120.0f;
  uint64_t qrt1_last_tx_seq = 0;
  int64_t qrt1_ack_ns = 0;
  int64_t next_qrt1_status = 0;

  int64_t last_pose = 0, last_send = 0;
  int64_t last_hello_sent_ns = 0;
  int64_t last_stall_probe_ns = 0;
  int64_t next_legacy_qrt1_probe_ns = 0;
  int64_t next_wakeup_burst_ns = 0;
  int wakeup_burst_remaining = 0;
  int64_t disconnected_since_ns = rigid_teleop::hostTimeNs();
  uint64_t last_seq = 0;
  uint32_t epoch = 0;

  auto disconnected = [&] {
    const int64_t now_ns = rigid_teleop::hostTimeNs();
    if (stream || handshake.hasStream()) {
      ROS_WARN("[QuestRigidMonitor] Pose stream timed out; re-handshaking with %s:%d", peer_str, port);
      nh.setParam("/quest3/connected", false);
    }
    stream = false;
    legacy_stream = false;
    last_pose = 0;
    last_send = 0;
    last_seq = 0;
    epoch = 0;
    qrt1_last_tx_seq = 0;
    qrt1_ack_ns = 0;
    next_qrt1_status = 0;
    next_legacy_qrt1_probe_ns = 0;
    wakeup_burst_remaining = 0;
    last_stall_probe_ns = 0;
    disconnected_since_ns = now_ns;
    handshake.onDisconnected(randomId16(), now_ns);
    qrt1_adapter.markSessionReset();
    {
      std::lock_guard<std::mutex> lk(haptic_mtx);
      latest_haptic.Clear();
      haptic_wire_seq = 0;
      latest_haptic_ns = 0;
      pending_haptic_push = false;
    }
  };

  while (ros::ok()) {
    const int64_t now = rigid_teleop::hostTimeNs();
    const int64_t active_timeout_ns =
        (handshake.mode() == ProtocolMode::kQrt1) ? kQrt1StreamTimeoutNs : kStreamTimeoutNs;
    if (stream && now - last_accepted_ns >= active_timeout_ns) disconnected();
    if (!stream && handshake.hasStream() && now - qrt1_ack_ns >= kQrt1StreamTimeoutNs) disconnected();

    if (!stream && !handshake.hasStream()) {
      if (dynamic_peer && (now - disconnected_since_ns) >= kDynamicRediscoverNs) {
        ROS_INFO("[QuestRigidMonitor] Re-discovering Quest peer on LAN after disconnect");
        address = discover(fd, broadcast_version, port);
        ep = endpoint(address, port);
        inet_ntop(AF_INET, &address, peer_str, sizeof(peer_str));
        disconnected_since_ns = rigid_teleop::hostTimeNs();
        handshake.onDisconnected(randomId16(), disconnected_since_ns);
        ROS_INFO("[QuestRigidMonitor] Re-discovered Quest peer %s:%d", peer_str, port);
      }
      const auto act = handshake.pollWaiting(now, randomId16);
      if (act.rotated_session) {
        ROS_INFO_THROTTLE(5., "[QuestRigidMonitor] QRT1 hello timeout (5s); rotated session_id for %s:%d",
                          peer_str, port);
      }
      if (act.send_beacon) {
        send_robot_wakeup_beacon(now);
      }
      if (act.send_hi) {
        sendDatagramBestEffort(fd, "hi", 2, ep, "Quest hi");
      }
      if (act.send_qrt1_hello) {
        const auto hello = encodeQrt1Hello(handshake.sessionId());
        if (!hello.empty()) {
          sendDatagramBestEffort(fd, hello.data(), hello.size(), ep, "Quest QRT1 Hello");
          last_hello_sent_ns = now;
        }
      }
    }

    // While running on legacy fallback, gently probe QRT1 every 2s so we seamlessly hot-upgrade
    // to 120 Hz QRT1 the moment Quest native routes come online.
    if (stream && handshake.mode() == ProtocolMode::kLegacy && configured_mode == ProtocolMode::kAuto &&
        now >= next_legacy_qrt1_probe_ns) {
      const auto hello = encodeQrt1Hello(handshake.sessionId());
      if (!hello.empty()) {
        sendDatagramBestEffort(fd, hello.data(), hello.size(), ep, "Quest QRT1 Upgrade Probe");
        last_hello_sent_ns = now;
      }
      next_legacy_qrt1_probe_ns = now + kLegacyQrt1UpgradeProbeNs;
    }

    // Spaced RobotDescription wakeup bursts right after stream activation so Quest 15170 client
    // reliably re-registers with robot_state_server across WiFi drops or startup ordering skew.
    if (stream && wakeup_burst_remaining > 0 && now >= next_wakeup_burst_ns) {
      send_robot_wakeup_beacon(now);
      --wakeup_burst_remaining;
      next_wakeup_burst_ns = now + 700'000'000LL;
    }

    if (handshake.mode() == ProtocolMode::kQrt1 && handshake.hasStream()) {
      bool send_now = (now >= next_qrt1_status);
      leju::teleop::v1::HapticCommand haptic_snapshot;
      bool attach_haptic = false;
      {
        std::lock_guard<std::mutex> lk(haptic_mtx);
        if (pending_haptic_push) {
          send_now = true;
          pending_haptic_push = false;
        }
        if (latest_haptic.event_seq() > 0 && (now - latest_haptic_ns) <= kQrt1HapticResendWindowNs) {
          haptic_snapshot = latest_haptic;
          attach_haptic = true;
        }
      }
      if (send_now) {
        const auto status = encodeQrt1ReceiverStatus(
            handshake.sessionId(), handshake.streamId(), true, qrt1_last_tx_seq,
            attach_haptic ? &haptic_snapshot : nullptr);
        if (!status.empty()) sendDatagramBestEffort(fd, status.data(), status.size(), ep, "Quest QRT1 ReceiverStatus");
        next_qrt1_status = now + kQrt1HeartbeatNs;
      }
      // Proactive mid-stream stall rescue: if an active QRT1 stream goes quiet for >= 180 ms
      // (e.g. Quest paused briefly or dropped a heartbeat), nudge immediately with ReceiverStatus +
      // Hello WITHOUT waiting for a full timeout blackout.
      if (stream && (now - last_accepted_ns) >= kQrt1StallProbeNs &&
          (now - last_stall_probe_ns) >= kQrt1StallProbeRetryNs) {
        const auto status = encodeQrt1ReceiverStatus(
            handshake.sessionId(), handshake.streamId(), true, qrt1_last_tx_seq,
            attach_haptic ? &haptic_snapshot : nullptr);
        if (!status.empty()) {
          sendDatagramBestEffort(fd, status.data(), status.size(), ep, "Quest QRT1 Stall ReceiverStatus");
        }
        // Only escalate to QRT1 Hello if silence exceeds 950 ms; sending Hello at 180 ms
        // forces Quest to rotate stream_id and resets active button edges mid-press.
        if ((now - last_accepted_ns) >= 750'000'000LL &&
            (now - last_hello_sent_ns) >= kFastRehelloMinGapNs) {
          const auto hello = encodeQrt1Hello(handshake.sessionId());
          if (!hello.empty()) {
            sendDatagramBestEffort(fd, hello.data(), hello.size(), ep, "Quest QRT1 Stall Hello");
            last_hello_sent_ns = now;
          }
        }
        last_stall_probe_ns = now;
        next_qrt1_status = now + kQrt1HeartbeatNs;
      }
    }

    int64_t deadline = stream ? (last_accepted_ns + active_timeout_ns)
                              : (handshake.hasStream() ? (qrt1_ack_ns + kQrt1StreamTimeoutNs)
                                                       : handshake.nextWakeDeadlineNs(now));
    if (handshake.mode() == ProtocolMode::kQrt1 && handshake.hasStream()) {
      deadline = std::min(deadline, next_qrt1_status);
      if (stream) {
        const int64_t next_probe = std::max(last_accepted_ns + kQrt1StallProbeNs,
                                            last_stall_probe_ns + kQrt1StallProbeRetryNs);
        deadline = std::min(deadline, next_probe);
      }
    }
    if (stream && handshake.mode() == ProtocolMode::kLegacy && configured_mode == ProtocolMode::kAuto &&
        next_legacy_qrt1_probe_ns > 0) {
      deadline = std::min(deadline, next_legacy_qrt1_probe_ns);
    }
    if (stream && wakeup_burst_remaining > 0 && next_wakeup_burst_ns > 0) {
      deadline = std::min(deadline, next_wakeup_burst_ns);
    }
    const int wait_ms = std::max(1, static_cast<int>((deadline - now + 999999) / 1000000));
    poll_fds[0].revents = 0;
    poll_fds[1].revents = 0;
    const int ready = poll(poll_fds, 2, wait_ms);
    if (ready < 0 && errno == EINTR) continue;
    if (!checked(ready, "Quest poll")) continue;
    if (poll_fds[1].revents & POLLIN) {
      uint8_t drain[64];
      while (::read(wake_pipe[0], drain, sizeof(drain)) > 0) {}
    }
    if (!(poll_fds[0].revents & POLLIN)) continue;

    char raw[65536];
    sockaddr_in from{};
    socklen_t from_len = sizeof(from);
    const auto n = ::recvfrom(fd, raw, sizeof(raw), 0, reinterpret_cast<sockaddr*>(&from), &from_len);
    const auto received = rigid_teleop::hostTimeNs();
    if (n < 0 && (errno == ECONNREFUSED || errno == EINTR || errno == EAGAIN)) {
      if (errno == ECONNREFUSED) disconnected();
      continue;
    }
    checked(static_cast<int>(n), "Quest recvfrom");
    if (from.sin_addr.s_addr != address.s_addr) continue;

    if ((n == 2 && std::memcmp(raw, "hi", 2) == 0) ||
        (n == 16 && std::memcmp(raw, "Message received", 16) == 0)) {
      handshake.onHiAckReceived(received);
      if (handshake.mode() != ProtocolMode::kQrt1 && !stream) {
        ROS_INFO_THROTTLE(5., "[QuestRigidMonitor] Handshake ACK from %s:%d; waiting for Quest pose stream",
                          peer_str, port);
      }
      continue;
    }

    if (configured_mode != ProtocolMode::kLegacy && n >= static_cast<ssize_t>(kQrt1MagicBytes) &&
        std::memcmp(raw, kQrt1Magic, kQrt1MagicBytes) == 0) {
      if (static_cast<size_t>(n) > kQrt1MaxDatagramBytes) {
        ROS_WARN_THROTTLE(2., "[QuestRigidMonitor] Oversize QRT1 datagram (%zd bytes)", static_cast<ssize_t>(n));
        continue;
      }
      leju::teleop::v1::Datagram dgram;
      if (!dgram.ParseFromArray(raw + kQrt1MagicBytes, static_cast<int>(n - kQrt1MagicBytes))) {
        ROS_WARN_THROTTLE(2., "[QuestRigidMonitor] Malformed QRT1 protobuf (%zd bytes)", static_cast<ssize_t>(n));
        continue;
      }
      if (dgram.version() != 1) continue;
      handshake.onQrt1PacketSeen(received);

      if (dgram.body_case() == leju::teleop::v1::Datagram::kHelloAck) {
        bool matched_prev = false;
        if (!handshake.matchesCurrentOrPreviousSession(
                dgram.session_id().data(), dgram.session_id().size(), &matched_prev)) {
          ROS_WARN_THROTTLE(2., "[QuestRigidMonitor] Ignoring QRT1 HelloAck with mismatched session_id from %s:%d",
                            peer_str, port);
          continue;
        }
        const auto& ack = dgram.hello_ack();
        if (!ack.accepted()) {
          ROS_WARN_THROTTLE(2.,
              "[QuestRigidMonitor] QRT1 HelloAck not accepted: reason='%s' nominal_hz=%.1f "
              "(holding stable session_id & 1 Hz RobotDescription(%d))",
              ack.reason().c_str(), ack.nominal_hz(), broadcast_version);
          continue;
        }
        const bool was_legacy = (handshake.mode() == ProtocolMode::kLegacy);
        const bool had_stream = handshake.hasStream();
        bool stream_replaced = false;
        if (!handshake.acceptHelloAck(
                dgram.session_id().data(), dgram.session_id().size(),
                dgram.stream_id().data(), dgram.stream_id().size(),
                received)) {
          // If Quest responded to a stall probe with a fresh stream_id on the same session,
          // seamlessly adopt it instead of dropping packets until timeout.
          if (had_stream &&
              handshake.adoptStreamOnCurrentSession(
                  dgram.session_id().data(), dgram.session_id().size(),
                  dgram.stream_id().data(), dgram.stream_id().size(),
                  received)) {
            stream_replaced = true;
          } else {
            continue;
          }
        }
        if (was_legacy) {
          ROS_INFO("[QuestRigidMonitor] Upgrading active protocol from legacy to QRT1 from %s:%d", peer_str, port);
          stream = false;
          legacy_stream = false;
        }
        if (!had_stream || stream_replaced) {
          qrt1_adapter.markSessionReset();
          qrt1_last_tx_seq = 0;
          qrt1_ack_ns = received;
          last_stall_probe_ns = 0;
          qrt1_nominal_hz = (std::isfinite(ack.nominal_hz()) && ack.nominal_hz() >= 30.f && ack.nominal_hz() <= 240.f)
                                ? ack.nominal_hz()
                                : 120.0f;
          ROS_INFO("[QuestRigidMonitor] QRT1 HelloAck from %s:%d (nominal_hz=%.1f, reason=%s%s%s)",
                   peer_str, port, qrt1_nominal_hz, ack.reason().c_str(),
                   matched_prev ? ", promoted_prev_session" : "",
                   stream_replaced ? ", stream_refreshed" : "");
          const auto status = encodeQrt1ReceiverStatus(
              handshake.sessionId(), handshake.streamId(), true, 0);
          if (!status.empty())
            sendDatagramBestEffort(fd, status.data(), status.size(), ep, "Quest QRT1 ReceiverStatus");
          next_qrt1_status = received + kQrt1HeartbeatNs;
        }
        continue;
      }

      // If Quest rotated its session_id or stream_id after a brief pause/swap while our old stream
      // has already gone silent for >= 120 ms, immediately tear down the stale stream and re-adopt /
      // re-handshake on this very packet instead of blacking out until kStreamTimeoutNs!
      const bool session_matches =
          dgram.session_id().size() == kQrt1IdBytes &&
          std::memcmp(dgram.session_id().data(), handshake.sessionId().data(), kQrt1IdBytes) == 0;
      const bool stream_matches =
          handshake.hasStream() && dgram.stream_id().size() == kQrt1IdBytes &&
          std::memcmp(dgram.stream_id().data(), handshake.streamId().data(), kQrt1IdBytes) == 0;
      if (handshake.hasStream() && dgram.body_case() == leju::teleop::v1::Datagram::kMotion &&
          (!session_matches || !stream_matches)) {
        const int64_t silent_ref = stream ? last_accepted_ns : qrt1_ack_ns;
        if (silent_ref > 0 && (received - silent_ref) >= kQrt1MismatchFastResetNs) {
          ROS_INFO("[QuestRigidMonitor] Detected rotated live QRT1 stream after %.0f ms silence; fast re-syncing",
                   (received - silent_ref) * 1e-6);
          disconnected();
        } else {
          continue;
        }
      }

      if (dgram.session_id().size() != kQrt1IdBytes ||
          std::memcmp(dgram.session_id().data(), handshake.sessionId().data(), kQrt1IdBytes) != 0) {
        // Quest is streaming a live QRT1 session with another session_id: send one fresh Hello + beacon;
        // if live MotionFrames keep arriving past kAdoptLiveSessionDelayNs (150 ms), adopt the
        // live session seamlessly so VR reconnects instantly without restarting the headset app.
        if (!handshake.hasStream()) {
          if (dgram.body_case() == leju::teleop::v1::Datagram::kMotion &&
              dgram.stream_id().size() == kQrt1IdBytes &&
              handshake.canAdoptLiveMotion(received) &&
              handshake.adoptLiveSession(
                  dgram.session_id().data(), dgram.session_id().size(),
                  dgram.stream_id().data(), dgram.stream_id().size(),
                  received)) {
            qrt1_adapter.markSessionReset();
            qrt1_last_tx_seq = 0;
            qrt1_ack_ns = received;
            last_stall_probe_ns = 0;
            qrt1_nominal_hz = 120.0f;
            ROS_INFO("[QuestRigidMonitor] Adopted live pre-restart QRT1 session from %s:%d (instant reconnect)",
                     peer_str, port);
            const auto status = encodeQrt1ReceiverStatus(
                handshake.sessionId(), handshake.streamId(), true, 0);
            if (!status.empty())
              sendDatagramBestEffort(fd, status.data(), status.size(), ep, "Quest QRT1 Adopted ReceiverStatus");
            next_qrt1_status = received + kQrt1HeartbeatNs;
            // Fall through to process this live MotionFrame immediately!
          } else {
            if ((received - last_hello_sent_ns) >= kFastRehelloMinGapNs) {
              if ((received - last_beacon_sent_ns) >= rigid_teleop::QuestHandshakePolicy::kBeaconRetryNs) {
                send_robot_wakeup_beacon(received);
              }
              const auto hello = encodeQrt1Hello(handshake.sessionId());
              if (!hello.empty()) {
                sendDatagramBestEffort(fd, hello.data(), hello.size(), ep, "Quest QRT1 Fast Re-Hello");
                last_hello_sent_ns = received;
                handshake.setNextHelloNs(received + rigid_teleop::QuestHandshakePolicy::kHelloRetryNs);
              }
            }
            continue;
          }
        } else {
          continue;
        }
      }
      if (dgram.body_case() != leju::teleop::v1::Datagram::kMotion) continue;
      if (!handshake.hasStream() || dgram.stream_id().size() != kQrt1IdBytes ||
          std::memcmp(dgram.stream_id().data(), handshake.streamId().data(), kQrt1IdBytes) != 0) {
        continue;
      }
      const auto sample = extractQrt1Sample(dgram.motion());
      rigid_teleop::Frame frame;
      std::string reject_reason;
      if (!qrt1_adapter.convert(sample, received, frame, &reject_reason)) {
        ROS_WARN_THROTTLE(2., "[QuestRigidMonitor] Rejected QRT1 MotionFrame: %s (tx_seq=%llu)",
                          reject_reason.c_str(), static_cast<unsigned long long>(sample.tx_seq));
        continue;
      }
      frame.nominal_rate_hz = qrt1_nominal_hz;
      qrt1_last_tx_seq = sample.tx_seq;
      if (!stream) {
        saveCachedQuestPeer(address, port);
        send_robot_wakeup_beacon(received);
        wakeup_burst_remaining = 2;
        next_wakeup_burst_ns = received + 500'000'000LL;
        nh.setParam("/quest3/connected", true);
        ROS_INFO("[QuestRigidMonitor] QRT1 pose stream active from %s:%d (nominal_hz=%.1f, epoch=%u, "
                 "pose_valid=[L:%d,R:%d,H:%d], vel_valid=[L:%d,R:%d,H:%d], in_valid=[L:%d,R:%d])",
                 peer_str, port, qrt1_nominal_hz, frame.tracking_epoch,
                 int(frame.pose_valid[0]), int(frame.pose_valid[1]), int(frame.pose_valid[2]),
                 int(frame.twist_valid[0]), int(frame.twist_valid[1]), int(frame.twist_valid[2]),
                 int(sample.left_input.valid), int(sample.right_input.valid));
      }
      stream = true;
      last_accepted_ns = received;
      frame.header.stamp = ros::Time::now();
      pub.publish(frame);
      joy.publish(frame.buttons);
      ROS_INFO_THROTTLE(5., "[QuestRigidMonitor] QRT1 accepted=%llu rejected=%llu epoch=%u "
                        "pose_valid=[L:%d,R:%d,H:%d] vel_valid=[L:%d,R:%d,H:%d] in_valid=[L:%d,R:%d]",
                        static_cast<unsigned long long>(qrt1_adapter.acceptedCount()),
                        static_cast<unsigned long long>(qrt1_adapter.rejectedCount()),
                        frame.tracking_epoch,
                        int(frame.pose_valid[0]), int(frame.pose_valid[1]), int(frame.pose_valid[2]),
                        int(frame.twist_valid[0]), int(frame.twist_valid[1]), int(frame.twist_valid[2]),
                        int(sample.left_input.valid), int(sample.right_input.valid));
      continue;
    }

    if (handshake.mode() == ProtocolMode::kQrt1) continue;

    rigid_teleop::Event event;
    if (!event.ParseFromArray(raw, static_cast<int>(n))) {
      ROS_WARN_THROTTLE(2., "[QuestRigidMonitor] Malformed Quest protobuf (%zd bytes)", static_cast<ssize_t>(n));
      continue;
    }
    if (event.has_item_mass_force_request()) {
      const std::string req_bytes = event.item_mass_force_request().SerializeAsString();
      if (!req_bytes.empty()) {
        std_msgs::UInt8MultiArray req_msg;
        req_msg.data.assign(req_bytes.begin(), req_bytes.end());
        wrench_req_pub.publish(req_msg);
      }
    }
    rigid_teleop::Frame frame;
    try {
      rigid_teleop::decodeQuest(event, received, frame);
    } catch (const std::invalid_argument& e) {
      ROS_WARN_THROTTLE(2., "%s", e.what());
      continue;
    }
    if (stream && (frame.legacy_quest != legacy_stream || frame.pose_time_ns <= last_pose ||
                   (!frame.legacy_quest &&
                    (frame.tracking_epoch < epoch || frame.frame_seq <= last_seq || frame.send_time_ns <= last_send)))) {
      continue;
    }
    handshake.setLegacyActive();
    if (!stream) {
      saveCachedQuestPeer(address, port);
      send_robot_wakeup_beacon(received);
      wakeup_burst_remaining = 2;
      next_wakeup_burst_ns = received + 500'000'000LL;
      next_legacy_qrt1_probe_ns = received + kLegacyQrt1UpgradeProbeNs;
      nh.setParam("/quest3/connected", true);
      ROS_INFO("[QuestRigidMonitor] Pose stream active from %s:%d (legacy=%d, valid=[%d,%d,%d], "
               "hand_tracking=%d, high_conf=%d)",
               peer_str, port, int(frame.legacy_quest), int(frame.pose_valid[0]), int(frame.pose_valid[1]),
               int(frame.pose_valid[2]), int(event.ishandtracking()), int(event.isdatahighconfidence()));
    }
    legacy_stream = frame.legacy_quest;
    stream = true;
    last_pose = frame.pose_time_ns;
    last_send = frame.send_time_ns;
    last_seq = frame.frame_seq;
    epoch = frame.tracking_epoch;
    frame.header.stamp = ros::Time::now();
    pub.publish(frame);
    joy.publish(frame.buttons);
    last_accepted_ns = rigid_teleop::hostTimeNs();
  }
  spinner.stop();
  disconnected();
  close(wake_pipe[0]);
  close(wake_pipe[1]);
  if (beacon_fd >= 0) close(beacon_fd);
  close(fd);
}
