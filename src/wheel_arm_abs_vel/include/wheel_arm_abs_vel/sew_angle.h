#pragma once
#include "wheel_arm_abs_vel/chest_wrist_mapping.h"

namespace wheel_arm_abs_vel::chest_wrist {
inline double sewAdmission(double x, double start, double full) {
  const double u = std::clamp((x - start) / (full - start), 0., 1.);
  return u*u*(3. - 2.*u);
}
inline double wrappedAngle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

struct SewAngle {
  double angle{}, admission{}, sigma{};
  Eigen::Vector3d tangent{Eigen::Vector3d::Zero()}, reference_tangent{Eigen::Vector3d::Zero()};
};

// Reference unit vector b defines zero swivel angle when the elbow radial aligns with b.
inline SewAngle sewAngleWithReference(const ElbowPlane& plane, const Eigen::Vector3d& reference_dir,
                                      double rmin, double rfull) {
  SewAngle out;
  if (!plane.valid_axis) return out;
  const double ref_norm = reference_dir.norm();
  if (!std::isfinite(ref_norm) || ref_norm <= 1.e-12) return out;
  const Eigen::Vector3d b = reference_dir / ref_norm;
  const Eigen::Vector3d projected = b - plane.axis * plane.axis.dot(b);
  out.sigma = projected.norm();
  constexpr double sigma_min = .10, sigma_full = .25;
  if (plane.radius <= rmin || out.sigma <= sigma_min) return out;
  const Eigen::Vector3d r0 = projected / out.sigma;
  out.tangent = plane.axis.cross(plane.radial);
  out.reference_tangent = plane.axis.cross(r0);
  out.angle = std::atan2(plane.axis.dot(r0.cross(plane.radial)), r0.dot(plane.radial));
  out.admission = sewAdmission(plane.radius,rmin,rfull)*sewAdmission(out.sigma,sigma_min,sigma_full);
  return out;
}

// +Z of the robot torso is the fixed reference direction on both arms.
inline SewAngle sewAngle(const ElbowPlane& plane, double rmin, double rfull) {
  return sewAngleWithReference(plane, Eigen::Vector3d::UnitZ(), rmin, rfull);
}

// Angular Jacobian in rad/rad for an arbitrary fixed unit reference direction b.
template<class JE, class JW>
Eigen::Matrix<double,1,JE::ColsAtCompileTime> sewJacobianWithReference(
    const Eigen::Vector3d& upper, const Eigen::Vector3d& foreaxis,
    const Eigen::Vector3d& reference_dir, const ElbowPlane& p, const SewAngle& s,
    const Eigen::MatrixBase<JE>& je_minus_js,
    const Eigen::MatrixBase<JW>& jw_minus_js) {
  const Eigen::Vector3d b = reference_dir.normalized();
  const Eigen::Matrix3d P = Eigen::Matrix3d::Identity() - p.axis*p.axis.transpose();
  return s.tangent.transpose()*je_minus_js/p.radius +
      ((p.axis.dot(b)/s.sigma)*s.reference_tangent.transpose() -
       (p.axis.dot(upper)/p.radius)*s.tangent.transpose()) * P * jw_minus_js / foreaxis.norm();
}

// Angular Jacobian in rad/rad. Call only when the radius and reference plane are admitted.
template<class JE, class JW>
Eigen::Matrix<double,1,JE::ColsAtCompileTime> sewJacobian(const Eigen::Vector3d& upper, const Eigen::Vector3d& foreaxis,
                              const ElbowPlane& p, const SewAngle& s,
                              const Eigen::MatrixBase<JE>& je_minus_js,
                              const Eigen::MatrixBase<JW>& jw_minus_js) {
  return sewJacobianWithReference(upper, foreaxis, Eigen::Vector3d::UnitZ(), p, s, je_minus_js, jw_minus_js);
}

}  // namespace wheel_arm_abs_vel::chest_wrist

