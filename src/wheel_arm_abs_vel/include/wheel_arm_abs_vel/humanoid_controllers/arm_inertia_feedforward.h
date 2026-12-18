#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace humanoid_controller {
using DrivenGains = Eigen::Matrix<double, 18, 1>;

inline DrivenGains configuredDdqGains(const std::vector<double>& values) {
  if (values.size() != 18)
    throw std::invalid_argument("ddq_feedforward_gains requires 4 waist and 14 arm gains");
  const Eigen::Map<const DrivenGains> gains(values.data());
  if (!gains.allFinite() || gains.minCoeff() < 0. || gains.maxCoeff() > 1.)
    throw std::invalid_argument("ddq_feedforward_gains must be finite and in [0,1]");
  return gains;
}

inline DrivenGains legacyDdqGains(double scalar, double arm_scale) {
  if (!(std::isfinite(scalar) && arm_scale >= 0. && arm_scale <= 1.))
    throw std::invalid_argument("invalid legacy ddq gain or arm scale");
  DrivenGains gains = DrivenGains::Constant(std::clamp(scalar, 0., 1.));
  gains.tail<14>() *= arm_scale;
  return gains;
}
}  // namespace humanoid_controller
