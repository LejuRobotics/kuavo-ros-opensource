#pragma once

#include "motion_capture_ik/SG100JointLimits.h"
#include "motion_capture_ik/json.hpp"
#include "sg100_device.h"

#include <ros/package.h>
#include <ros/ros.h>

#include <cstdio>
#include <cstdlib>
#include <cerrno>
#include <cmath>
#include <exception>
#include <fcntl.h>
#include <fstream>
#include <string>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

namespace HighlyDynamic {

inline std::string resolveSg100RobotUrdf(const ros::NodeHandle& nh) {
  std::string path;
  if (nh.getParam("/urdfFile", path) && !path.empty()) {
    return path;
  }
  int version = 0;
  std::string version_text;
  if (nh.getParam("/robot_version", version)) {
    if (version > 0) version_text = std::to_string(version);
  } else if (const char* env_version = std::getenv("ROBOT_VERSION")) {
    version_text = env_version;
  }
  if (version_text.empty() || version_text.find_first_not_of("0123456789") != std::string::npos) {
    return {};
  }
  const std::string assets = ros::package::getPath("kuavo_assets");
  if (assets.empty()) return {};
  const std::string model = "biped_s" + version_text;
  return assets + "/models/" + model + "/urdf/" + model + ".urdf";
}

inline bool lockSg100Config(const std::string& directory, int& fd) {
  fd = ::open(directory.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
  if (fd < 0 || ::flock(fd, LOCK_EX | LOCK_NB) != 0) {
    if (fd >= 0) ::close(fd);
    fd = -1;
    ROS_ERROR("SG100 cannot lock configuration directory %s", directory.c_str());
    return false;
  }
  return true;
}

inline void unlockSg100Config(int& fd) {
  if (fd >= 0) ::close(fd);
  fd = -1;
}

inline bool stageSg100AngleMap(const SG100JointLimits& limits, const std::string& path,
                              std::string& pending) {
  try {
    struct stat original{};
    const bool has_local_map = ::lstat(path.c_str(), &original) == 0;
    std::string source = path;
    if (!has_local_map) {
      if (errno != ENOENT) return false;
      source = path.substr(0, path.find_last_of('/')) + "/joint_angle_map.default.json";
      if (::lstat(source.c_str(), &original) != 0) return false;
    }
    if (!S_ISREG(original.st_mode)) return false;
    std::ifstream input(source);
    nlohmann::json root;
    input >> root;
    auto& joints = root.at("joint_angle_map");
    if (!joints.is_array() || joints.size() != SG100JointLimits::kDof) return false;

    const auto previous = joints;
    constexpr double rad_to_deg = 180.0 / 3.14159265358979323846;
    for (std::size_t i = 0; i < SG100JointLimits::kDof; ++i) {
      auto& joint = joints.at(i);
      const double a = joint.at("a").get<double>();
      const double b = joint.at("b").get<double>();
      if (!std::isfinite(a) || a == 0.0 || !std::isfinite(b)) return false;
      joint["min_angle"] = limits.lower()[i] * rad_to_deg;
      joint["max_angle"] = limits.upper()[i] * rad_to_deg;
    }
    if (has_local_map && joints == previous) return true;

    const std::string contents = root.dump(2) + "\n";
    pending = path + ".tmp-XXXXXX";
    const int fd = ::mkstemp(&pending[0]);
    if (fd < 0) {
      pending.clear();
      return false;
    }
    std::FILE* output = ::fdopen(fd, "w");
    if (!output) {
      ::close(fd);
      return false;
    }
    struct stat stage{};
    const bool ok = ::fstat(fd, &stage) == 0 &&
        (!has_local_map || (stage.st_uid == original.st_uid && stage.st_gid == original.st_gid) ||
         ::fchown(fd, original.st_uid, original.st_gid) == 0) &&
        ::fchmod(fd, original.st_mode & 0777) == 0 &&
        std::fwrite(contents.data(), 1, contents.size(), output) == contents.size() &&
        std::fflush(output) == 0;
    const bool closed = std::fclose(output) == 0;
    return ok && closed;
  } catch (const std::exception& e) {
    ROS_ERROR("SG100 failed to stage angle map %s: %s", path.c_str(), e.what());
    return false;
  }
}

inline bool updateSg100AngleMaps(const std::string& urdf, const std::string& base,
                               bool left, bool right) {
  if (urdf.empty()) {
    ROS_ERROR("SG100 needs /urdfFile or a robot version before SDK initialization");
    return false;
  }
  const bool enabled[] = {left, right};
  const char* sides[] = {"left", "right"};
  const std::string paths[] = {base + "/left/joint_angle_map.json",
                               base + "/right/joint_angle_map.json"};
  SG100JointLimits limits[2];
  for (int i = 0; i < 2; ++i) {
    if (!enabled[i]) continue;
    if (std::ifstream(base + "/" + sides[i] + "/joint_angle_map_v3.0.json").good()) {
      ROS_ERROR("SG100 %s has a v3 angle map override in %s", sides[i], base.c_str());
      return false;
    }
    if (!limits[i].load(urdf, i == 0 ? "l_" : "r_")) {
      ROS_ERROR("SG100 %s limits unavailable in %s", sides[i], urdf.c_str());
      return false;
    }
  }
  std::string pending[2];
  bool ok = true;
  for (int i = 0; i < 2; ++i) {
    if (enabled[i] && !stageSg100AngleMap(limits[i], paths[i], pending[i])) {
      ROS_ERROR("SG100 could not stage updated limits for %s", paths[i].c_str());
      ok = false;
      break;
    }
  }
  // Prepare all enabled maps before publishing either one. The SDK has not started.
  for (int i = 0; ok && i < 2; ++i) {
    if (!pending[i].empty() && std::rename(pending[i].c_str(), paths[i].c_str()) != 0) {
      ROS_ERROR("SG100 could not replace %s", paths[i].c_str());
      ok = false;
    }
  }
  for (const auto& file : pending) {
    if (!file.empty()) std::remove(file.c_str());
  }
  if (ok) ROS_INFO("SG100 synchronized angle maps in %s with URDF %s", base.c_str(), urdf.c_str());
  return ok;
}

template <typename SafetyState>
bool activateSg100AngleMap(SG100Device& hand, const std::string& path, SG100AngleMapHand side,
                           const SafetyState& expected) {
  struct stat before{}, after{};
  SG100AngleMapParams map;
  if (::lstat(path.c_str(), &before) != 0 || !S_ISREG(before.st_mode) ||
      !LoadJointAngleMapFile(path, side, map).success) {
    return false;
  }
  constexpr float deg_to_rad = static_cast<float>(3.14159265358979323846 / 180.0);
  for (std::size_t i = 0; i < map.size(); ++i) {
    if (map[i].a != expected.map_a[i] || map[i].b != expected.map_b[i] ||
        map[i].min_angle * deg_to_rad != expected.lower[i] ||
        map[i].max_angle * deg_to_rad != expected.upper[i]) {
      ROS_ERROR_THROTTLE(1.0, "SG100 angle map changed after startup: %s, restart the hand driver",
                         path.c_str());
      return false;
    }
  }
  if (!hand.SetAngleMapHand(side) || !hand.ValidateAngleMap() ||
      hand.GetAngleMapStatus().source_file != path || ::lstat(path.c_str(), &after) != 0) {
    return false;
  }
  // Ensure the file validated by the driver was not replaced during SDK loading.
  return before.st_dev == after.st_dev && before.st_ino == after.st_ino &&
      before.st_size == after.st_size && before.st_ctim.tv_sec == after.st_ctim.tv_sec &&
      before.st_ctim.tv_nsec == after.st_ctim.tv_nsec;
}

}  // namespace HighlyDynamic
