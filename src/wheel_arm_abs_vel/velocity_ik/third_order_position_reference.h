#pragma once
#include "continuous_reference.h"
#include "fixed_bandwidth_reference.h"

namespace velocity_ik {
// H(s)=w^3/(s+w)^3. Preserve the actual -3dB cutoff when changing order.
// Exact ZOH integration: a new observation changes jerk, while p/v/a remain
// continuous. All three states describe the same Cartesian trajectory.
inline double thirdOrderPositionNaturalHz(double cutoff) {
  return cutoff/std::sqrt(std::cbrt(2.)-1.);
}
inline void stepThirdOrderPosition(ContinuousVector& r,
                                  const Eigen::Vector3d& target,
                                  double dt,double cutoff) {
  if(!target.allFinite())return;
  if(!r.valid)r.reset(target);
  if(!std::isfinite(dt)||dt<=0.||!std::isfinite(cutoff)||cutoff<=0.)return;
  const double w=2.*3.14159265358979323846*thirdOrderPositionNaturalHz(cutoff);
  const Eigen::Vector3d A=r.p-target;
  const Eigen::Vector3d B=r.v+w*A;
  const Eigen::Vector3d C=.5*(r.a+2.*w*r.v+w*w*A);
  const Eigen::Vector3d S=A+B*dt+C*dt*dt;
  const Eigen::Vector3d D=B+2.*C*dt;
  const double decay=std::exp(-w*dt);
  r.p=target+S*decay;
  r.v=(D-w*S)*decay;
  r.a=(2.*C-2.*w*D+w*w*S)*decay;
}
// Critically damped third-order SO(3) orientation shaper with matching -3 dB
// cutoff: j = w^3 * Log(target * q^-1) - 3 w^2 v - 3 w a.
// Maintains continuous q, spatial angular velocity v, and spatial angular
// acceleration a across 120 Hz ZOH updates (zero overshoot, zero 120 Hz
// angular-acceleration sawtooth into wrist joints).
inline void stepThirdOrderRotation(ContinuousRotation& r,
                                   const Eigen::Quaterniond& target,
                                   double dt, double cutoff) {
  if (!target.coeffs().allFinite() || target.squaredNorm() < 1e-24) return;
  if (!r.valid) r.reset(target);
  if (!std::isfinite(dt) || dt <= 0. || !std::isfinite(cutoff) || cutoff <= 0.) return;
  const double w = 2. * 3.14159265358979323846 * thirdOrderPositionNaturalHz(cutoff);
  if (w * dt > 30.) {
    // exp(-30) < 1e-13: converged to machine precision; avoids unbounded RT substeps on huge dt.
    r.reset(target);
    return;
  }
  const double w2 = w * w;
  const double w3 = w2 * w;
  const int steps = std::clamp(int(std::ceil(dt / .0005)), 1, 400);
  const double h = dt / steps;
  for (int i = 0; i < steps; ++i) {
    const Eigen::Vector3d k1_q = r.v;
    const Eigen::Vector3d k1_v = r.a;
    const Eigen::Vector3d k1_a = w3 * fixedRotationError(target, r.q) - 3. * w2 * r.v - 3. * w * r.a;

    const Eigen::Quaterniond q2 = fixedRotationAdvance(r.q, .5 * h * k1_q);
    const Eigen::Vector3d v2 = r.v + .5 * h * k1_v;
    const Eigen::Vector3d a2 = r.a + .5 * h * k1_a;
    const Eigen::Vector3d k2_q = v2;
    const Eigen::Vector3d k2_v = a2;
    const Eigen::Vector3d k2_a = w3 * fixedRotationError(target, q2) - 3. * w2 * v2 - 3. * w * a2;

    const Eigen::Quaterniond q3 = fixedRotationAdvance(r.q, .5 * h * k2_q);
    const Eigen::Vector3d v3 = r.v + .5 * h * k2_v;
    const Eigen::Vector3d a3 = r.a + .5 * h * k2_a;
    const Eigen::Vector3d k3_q = v3;
    const Eigen::Vector3d k3_v = a3;
    const Eigen::Vector3d k3_a = w3 * fixedRotationError(target, q3) - 3. * w2 * v3 - 3. * w * a3;

    const Eigen::Quaterniond q4 = fixedRotationAdvance(r.q, h * k3_q);
    const Eigen::Vector3d v4 = r.v + h * k3_v;
    const Eigen::Vector3d a4 = r.a + h * k3_a;
    const Eigen::Vector3d k4_q = v4;
    const Eigen::Vector3d k4_v = a4;
    const Eigen::Vector3d k4_a = w3 * fixedRotationError(target, q4) - 3. * w2 * v4 - 3. * w * a4;

    r.q = fixedRotationAdvance(r.q, (h / 6.) * (k1_q + 2. * k2_q + 2. * k3_q + k4_q));
    r.v += (h / 6.) * (k1_v + 2. * k2_v + 2. * k3_v + k4_v);
    r.a += (h / 6.) * (k1_a + 2. * k2_a + 2. * k3_a + k4_a);
  }
}
} // namespace velocity_ik
