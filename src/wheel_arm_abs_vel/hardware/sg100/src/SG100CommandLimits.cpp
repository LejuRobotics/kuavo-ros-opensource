#include "wheel_arm_abs_vel/sg100/SG100CommandLimits.h"

#include "motion_capture_ik/json.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <stdexcept>

namespace HighlyDynamic {

bool SG100CommandLimits::loadUrdf(const std::string& path, const std::string& prefix) {
  bounds_.reset();
  SG100JointLimits urdf;
  if (!urdf.load(path, prefix)) return false;

  JointBounds bounds;
  for (std::size_t i = 0; i < bounds.size(); ++i) {
    bounds[i] = {urdf.lower().at(i), urdf.upper().at(i)};
  }
  bounds_ = bounds;
  return true;
}

bool SG100CommandLimits::loadJson(const std::string& path) {
  bounds_.reset();
  std::string resolved_path = path;
  std::ifstream input(resolved_path);
  constexpr const char* kMapSuffix = "/joint_angle_map.json";
  constexpr std::size_t kMapSuffixLen = 21;
  if (!input && path.size() >= kMapSuffixLen &&
      path.compare(path.size() - kMapSuffixLen, kMapSuffixLen, kMapSuffix) == 0) {
    resolved_path = path.substr(0, path.size() - kMapSuffixLen) + "/joint_angle_map.default.json";
    input.clear();
    input.open(resolved_path);
  }
  if (!input) {
    std::fprintf(stderr, "[SG100CommandLimits] Cannot open %s\n", path.c_str());
    return false;
  }
  const auto root = nlohmann::json::parse(input, nullptr, false);
  const auto joints = root.find("joint_angle_map");
  JointBounds bounds;
  if (joints == root.end() || !joints->is_array() || joints->size() != bounds.size()) {
    std::fprintf(stderr, "[SG100CommandLimits] Expected %zu joints in %s\n", bounds.size(), path.c_str());
    return false;
  }

  constexpr double radiansPerDegree = 3.14159265358979323846 / 180.0;
  for (std::size_t i = 0; i < bounds.size(); ++i) {
    const auto& joint = joints->at(i);
    for (const char* key : {"a", "b", "min_angle", "max_angle"}) {
      const auto field = joint.find(key);
      if (field == joint.end() || !field->is_number() || !std::isfinite(field->get<double>())) {
        std::fprintf(stderr, "[SG100CommandLimits] Invalid %s on joint %zu in %s\n", key, i, path.c_str());
        return false;
      }
    }
    const double lower = joint.at("min_angle").get<double>();
    const double upper = joint.at("max_angle").get<double>();
    if (joint.at("a").get<double>() == 0.0 || lower > upper) {
      std::fprintf(stderr, "[SG100CommandLimits] Invalid scale or bounds on joint %zu in %s\n", i, path.c_str());
      return false;
    }
    bounds[i] = {lower * radiansPerDegree, upper * radiansPerDegree};
  }
  bounds_ = bounds;
  return true;
}

void SG100CommandLimits::clamp(std::vector<float>& positions) const {
  const auto& bounds = bounds_.value();
  if (positions.size() != bounds.size()) throw std::invalid_argument("SG100 command must have 11 positions");
  for (std::size_t i = 0; i < bounds.size(); ++i) {
    positions[i] = static_cast<float>(std::clamp(static_cast<double>(positions[i]), bounds[i].lower, bounds[i].upper));
  }
}

}  // namespace HighlyDynamic
