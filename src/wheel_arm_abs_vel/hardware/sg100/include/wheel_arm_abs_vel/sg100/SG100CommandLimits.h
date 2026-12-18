#pragma once

#include "motion_capture_ik/SG100JointLimits.h"

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace HighlyDynamic {

class SG100CommandLimits {
 public:
  bool loadUrdf(const std::string& path, const std::string& prefix);
  bool loadJson(const std::string& path);
  void clamp(std::vector<float>& positions) const;

 private:
  struct Bounds {
    double lower;
    double upper;
  };
  using JointBounds = std::array<Bounds, SG100JointLimits::kDof>;
  std::optional<JointBounds> bounds_;
};

}  // namespace HighlyDynamic
