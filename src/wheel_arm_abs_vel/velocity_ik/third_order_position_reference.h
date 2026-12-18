#pragma once
#include "continuous_reference.h"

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
  if(!r.valid)r.reset(target);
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

// Lie-group SO(3) 3rd-order critically damped C^2 reference filter matching
// stepThirdOrderPosition: exact same natural frequency w and group delay 3/w,
// with continuous (q, omega, alpha) so wrist J5/J6/J7 NEVER suffers angular acceleration steps.
// Passivity-bounded for omega_ff = g_ff * omega_target when g_ff <= 1/sqrt(3) (~0.577): |H(jw)| <= 1.
inline Eigen::Vector3d thirdOrderRotationLogError(const Eigen::Quaterniond& target,
                                                  const Eigen::Quaterniond& q) {
  Eigen::Quaterniond d = (target.normalized() * q.conjugate()).normalized();
  if (d.w() < 0.) d.coeffs() *= -1.;
  const Eigen::AngleAxisd aa(d);
  if (!std::isfinite(aa.angle()) || !aa.axis().allFinite() || aa.angle() < 1.e-14) {
    return Eigen::Vector3d::Zero();
  }
  return aa.angle() * aa.axis();
}

inline Eigen::Quaterniond thirdOrderRotationExpAdvance(const Eigen::Quaterniond& q,
                                                       const Eigen::Vector3d& dtheta) {
  const double angle = dtheta.norm();
  if (angle < 1.e-14 || !dtheta.allFinite()) return q;
  return (Eigen::Quaterniond(Eigen::AngleAxisd(angle, dtheta / angle)) * q).normalized();
}

inline void stepThirdOrderRotation(ContinuousRotation& r,
                                   const Eigen::Quaterniond& target,
                                   const Eigen::Vector3d& omega_ff,
                                   double dt, double cutoff) {
  if (!r.valid) r.reset(target);
  const Eigen::Quaterniond q_target = target.normalized();
  const double w = 2. * 3.14159265358979323846 * thirdOrderPositionNaturalHz(cutoff);
  const double w2 = w * w;
  const double w3 = w2 * w;
  // RK4 integration on SO(3) tangent bundle (h <= 0.5 ms => w*h <= 0.09 even at 15 Hz).
  const int steps = std::max(1, static_cast<int>(std::ceil(dt / 0.0005)));
  const double h = dt / steps;
  for (int i = 0; i < steps; ++i) {
    const Eigen::Vector3d k1_q = r.v;
    const Eigen::Vector3d k1_v = r.a;
    const Eigen::Vector3d k1_a =
        w3 * thirdOrderRotationLogError(q_target, r.q) + 3. * w2 * (omega_ff - r.v) - 3. * w * r.a;

    const Eigen::Quaterniond q2 = thirdOrderRotationExpAdvance(r.q, 0.5 * h * k1_q);
    const Eigen::Vector3d v2 = r.v + 0.5 * h * k1_v;
    const Eigen::Vector3d a2 = r.a + 0.5 * h * k1_a;
    const Eigen::Vector3d k2_q = v2;
    const Eigen::Vector3d k2_v = a2;
    const Eigen::Vector3d k2_a =
        w3 * thirdOrderRotationLogError(q_target, q2) + 3. * w2 * (omega_ff - v2) - 3. * w * a2;

    const Eigen::Quaterniond q3 = thirdOrderRotationExpAdvance(r.q, 0.5 * h * k2_q);
    const Eigen::Vector3d v3 = r.v + 0.5 * h * k2_v;
    const Eigen::Vector3d a3 = r.a + 0.5 * h * k2_a;
    const Eigen::Vector3d k3_q = v3;
    const Eigen::Vector3d k3_v = a3;
    const Eigen::Vector3d k3_a =
        w3 * thirdOrderRotationLogError(q_target, q3) + 3. * w2 * (omega_ff - v3) - 3. * w * a3;

    const Eigen::Quaterniond q4 = thirdOrderRotationExpAdvance(r.q, h * k3_q);
    const Eigen::Vector3d v4 = r.v + h * k3_v;
    const Eigen::Vector3d a4 = r.a + h * k3_a;
    const Eigen::Vector3d k4_q = v4;
    const Eigen::Vector3d k4_v = a4;
    const Eigen::Vector3d k4_a =
        w3 * thirdOrderRotationLogError(q_target, q4) + 3. * w2 * (omega_ff - v4) - 3. * w * a4;

    r.q = thirdOrderRotationExpAdvance(r.q, (h / 6.) * (k1_q + 2. * k2_q + 2. * k3_q + k4_q));
    r.v += (h / 6.) * (k1_v + 2. * k2_v + 2. * k3_v + k4_v);
    r.a += (h / 6.) * (k1_a + 2. * k2_a + 2. * k3_a + k4_a);
  }
}

inline void stepThirdOrderRotation(ContinuousRotation& r,
                                   const Eigen::Quaterniond& target,
                                   double dt, double cutoff) {
  stepThirdOrderRotation(r, target, Eigen::Vector3d::Zero(), dt, cutoff);
}
} // namespace velocity_ik
