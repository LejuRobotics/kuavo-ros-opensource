#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>

namespace wheel_arm_abs_vel::chest_wrist {

struct Pose {
  Eigen::Vector3d position;
  Eigen::Quaterniond orientation;
};

struct SourceGeometry {
  Eigen::Vector3d wrist_offset_raw;
  Eigen::Matrix3d side_axes;
  Eigen::Matrix3d source_to_tcp;
};

inline Pose observePalm(const Eigen::Vector3d& chest, const Eigen::Matrix3d& axes, const Pose& palm,
                        const SourceGeometry& geometry) {
  const Eigen::Vector3d source = axes * (palm.position - chest);
  const Eigen::Matrix3d raw = axes * palm.orientation.toRotationMatrix();
  return {source + raw * geometry.wrist_offset_raw,
          Eigen::Quaterniond(raw * geometry.side_axes * geometry.source_to_tcp).normalized()};
}

inline Pose observe(const Pose& chest, const Pose& palm, const Eigen::Matrix3d& neutral,
                    const SourceGeometry& geometry) {
  return observePalm(chest.position, neutral * chest.orientation.toRotationMatrix().transpose(), palm, geometry);
}

// The baseline hand observation reads only these three Quest frames.
constexpr std::size_t chest_index = 23;
constexpr std::array<std::size_t, 2> palm_indices{{4, 5}};

template <typename ReadPose, typename OnWrist>
void visitQuestWrists(std::size_t count, ReadPose read, const Eigen::Matrix3d& neutral,
                      const std::array<SourceGeometry, 2>& geometry, OnWrist emit) {
  if (count <= chest_index) return;
  const auto chest = read(chest_index);
  if (!chest) return;
  const Eigen::Matrix3d axes = neutral * chest->orientation.toRotationMatrix().transpose();
  for (std::size_t arm = 0; arm < palm_indices.size(); ++arm) {
    const auto palm = read(palm_indices[arm]);
    if (palm) emit(arm, observePalm(chest->position, axes, *palm, geometry[arm]), chest->position, axes);
  }
}

template <typename ReadPose>
std::array<std::optional<Pose>, 2> observeQuestFrame(std::size_t count, ReadPose read,
    const Eigen::Matrix3d& neutral, const std::array<SourceGeometry, 2>& geometry) {
  std::array<std::optional<Pose>, 2> wrists;
  visitQuestWrists(count, read, neutral, geometry,
      [&](std::size_t arm, const Pose& wrist, const auto&, const auto&) { wrists[arm] = wrist; });
  return wrists;
}

struct Target {
  Pose joint7;
  Pose tcp;
};

inline Target fromJoint7(const Pose& joint7, const Pose& tool) {
  return {joint7, {joint7.position + joint7.orientation * tool.position,
                   (joint7.orientation * tool.orientation).normalized()}};
}

// Both targets are expressed in the robot torso. Lengths use J7, excluding the tool.
struct ArmGeometry {
  Eigen::Vector3d shoulder{Eigen::Vector3d::Zero()};
  double upper{}, reach{};
  static ArmGeometry fromNeutral(const Eigen::Vector3d& s, const Eigen::Vector3d& e,
                                 const Eigen::Vector3d& w) {
    const double upper = (e - s).norm(), forearm = (w - e).norm();
    if (!(std::isfinite(upper) && upper > 0. && std::isfinite(forearm) && forearm > 0.))
      throw std::invalid_argument("invalid shoulder/J4/J7 geometry");
    return {s, upper, upper + forearm};
  }

  struct Points { Eigen::Vector3d wrist, elbow; };
  Points map(const Eigen::Vector3d& human_shoulder, const Eigen::Vector3d& human_elbow,
             const Eigen::Vector3d& human_wrist) const {
    const Eigen::Vector3d upper_segment = human_elbow - human_shoulder;
    const double upper_length = upper_segment.norm();
    const double frame_length = upper_length + (human_wrist - human_elbow).norm();
    if (!std::isfinite(frame_length) || frame_length < 1.e-6 || upper_length == 0.)
      throw std::invalid_argument("degenerate Quest arm length or upper-arm direction");
    return {shoulder + reach * ((human_wrist - human_shoulder) / frame_length),
            shoulder + upper * (upper_segment / upper_length)};
  }
};

struct V1Config {
  bool enabled{false};
  double wrist_to_tcp_position_ratio{0.0};
  double proximal_regularization_scale{4.0}, elbow_regularization_scale{2.0}, wrist_regularization_scale{1.0};
  double wrist_extra_reserve_scale{1.0};
  double w_posture{0.};
  bool reach_enabled{false};
  double reach_min_ratio{0.30}, reach_max_ratio{0.965}, reach_transition_m{0.010};
  double swivel_weight{0.}, swivel_gain{0.25};
  double swivel_min_radius_m{0.050}, swivel_full_radius_m{0.100};

  // Arm-local index, in J1..J7 order. Multipliers apply once to the quadratic cost.
  double velocityCost(int joint) const {
    if (joint < 3) return proximal_regularization_scale;
    if (joint == 3) return elbow_regularization_scale;
    return wrist_regularization_scale;
  }

  void validate() const {
    for (const double x : {wrist_to_tcp_position_ratio, proximal_regularization_scale, elbow_regularization_scale, wrist_extra_reserve_scale,
         wrist_regularization_scale, w_posture, reach_min_ratio, reach_max_ratio,
         reach_transition_m, swivel_weight, swivel_gain, swivel_min_radius_m, swivel_full_radius_m})
      if (!std::isfinite(x)) throw std::invalid_argument("non-finite chest_wrist/v1 parameter");
    if (wrist_to_tcp_position_ratio < 0. || wrist_to_tcp_position_ratio > 1. ||
        proximal_regularization_scale <= 0. || elbow_regularization_scale <= 0. || wrist_regularization_scale <= 0. ||
        wrist_extra_reserve_scale < 0. || wrist_extra_reserve_scale > 1. || w_posture < 0. ||
        reach_min_ratio < 0. || reach_min_ratio >= reach_max_ratio || reach_max_ratio > 1. ||
        reach_transition_m <= 0. || swivel_weight < 0. || swivel_gain < 0. ||
        swivel_min_radius_m < 0. || swivel_full_radius_m <= swivel_min_radius_m)
      throw std::invalid_argument("invalid chest_wrist/v1 bounds, gain or weight");
  }
};

// Both offsets locate the same point on the rigid tool. FK and the point Jacobian use
// the J7-local offset; the Cartesian shaper uses the TCP-local displacement.
struct TranslationPoint {
  Eigen::Vector3d from_j7, from_tcp;

  static TranslationPoint onTool(const Pose& tool, double ratio) {
    return {ratio * tool.position,
            (ratio - 1.) * (tool.orientation.conjugate() * tool.position)};
  }

  Eigen::Vector3d torsoOffset(const Eigen::Quaterniond& tcp) const { return tcp * from_tcp; }

  void shift(Eigen::Vector3d& position, Eigen::Vector3d& velocity, const Eigen::Quaterniond& tcp,
             const Eigen::Vector3d& omega, double sign) const {
    const Eigen::Vector3d lever = sign * torsoOffset(tcp);
    position += lever;
    velocity += omega.cross(lever);
  }
};

struct ReachShell {
  double lower{}, upper{}, width{};

  static ReachShell fromArm(double length, const V1Config& config) {
    ReachShell shell{length * config.reach_min_ratio, length * config.reach_max_ratio,
                     config.reach_transition_m};
    if (!(std::isfinite(length) && length > 0. && 2. * shell.width <= shell.upper - shell.lower))
      throw std::invalid_argument("chest_wrist reach transition exceeds the URDF reach interval");
    return shell;
  }

  // C1 joins: constant outside, identity in the middle, matching slopes 0 and 1.
  double distance(double d) const {
    if (d <= lower - width) return lower;
    if (lower > 0. && d < lower + width) {
      const double x = d - lower + width;
      return lower + x*x / (4.*width);
    }
    if (d <= upper - width) return d;
    if (d >= upper + width) return upper;
    const double x = upper + width - d;
    return upper - x*x / (4.*width);
  }

  Eigen::Vector3d apply(const Eigen::Vector3d& shoulder, const Eigen::Vector3d& wrist) const {
    const Eigen::Vector3d v = wrist - shoulder;
    const double d = v.norm(), bounded = distance(d);
    if (d == bounded) return wrist;
    if (d == 0.) throw std::domain_error("shoulder and commanded J7 coincide at positive minimum reach");
    return shoulder + (bounded / d) * v;
  }
};

struct ElbowPlane {
  Eigen::Vector3d axis{Eigen::Vector3d::Zero()}, radial{Eigen::Vector3d::Zero()};
  double radius{0.};
  bool valid_axis{false}, extended{false};
};

inline ElbowPlane elbowPlane(const Eigen::Vector3d& shoulder, const Eigen::Vector3d& elbow,
                             const Eigen::Vector3d& wrist, double min_radius = 0.) {
  ElbowPlane plane;
  const Eigen::Vector3d sw = wrist - shoulder;
  const double length = sw.norm();
  if (length <= 1.e-12) return plane;  // No shoulder-wrist axis exists.
  plane.axis = sw / length;
  const Eigen::Vector3d upper = elbow - shoulder;
  plane.valid_axis = upper.squaredNorm() > 1.e-24 && (wrist-elbow).squaredNorm() > 1.e-24;
  plane.extended = upper.dot(wrist - elbow) > 0.;
  plane.radial = upper - plane.axis * plane.axis.dot(upper);
  plane.radius = plane.radial.norm();
  if (plane.radius > min_radius) plane.radial /= plane.radius;
  return plane;
}

struct SwivelTask {
  Eigen::Vector3d tangent{Eigen::Vector3d::Zero()};
  double error{0.}, weight{0.};

  template<typename Derived>
  Eigen::RowVectorXd jacobian(const Eigen::MatrixBase<Derived>& elbow_relative_to_shoulder) const {
    return tangent.transpose() * elbow_relative_to_shoulder;
  }
};

inline SwivelTask swivelTask(const ElbowPlane& human, const ElbowPlane& robot,
                             const V1Config& config) {
  const auto admission = [&](double radius) {
    const double x = std::clamp((radius - config.swivel_min_radius_m) /
        (config.swivel_full_radius_m - config.swivel_min_radius_m), 0., 1.);
    return x*x*(3.-2.*x);
  };
  SwivelTask task;
  const double weight = config.swivel_weight * admission(human.radius) * admission(robot.radius);
  if (weight == 0.) return task;
  task.tangent = robot.axis.cross(robot.radial);
  const double x = robot.radial.dot(human.radial), y = task.tangent.dot(human.radial);
  // A human radial parallel to the robot axis has no observable azimuth either.
  const double projected_squared = x*x + y*y;
  if (projected_squared <= 1.e-24) return task;
  task.error = std::atan2(y, x);
  task.weight = weight * projected_squared;
  return task;
}

inline void addPostureSpring(double q, double q_nom, double dt, double weight,
                             double& h, double& g) {
  h += 2. * weight * dt * dt;
  g += 2. * weight * dt * (q - q_nom);
}

class Mapping {
 public:
  void engage(const Pose& wrist, const Pose& joint7, const Pose& tool) {
    wrist_at_engage_ = wrist;
    robot_at_engage_ = fromJoint7(joint7, tool);
    previous_tcp_ = robot_at_engage_.tcp.orientation;
  }

  Eigen::Quaterniond joint7Orientation(const Eigen::Quaterniond& wrist, const Pose& tool) {
    const auto delta = (wrist * wrist_at_engage_.orientation.conjugate()).normalized();
    auto tcp = (delta * robot_at_engage_.tcp.orientation).normalized();
    if (tcp.dot(previous_tcp_) < 0.) tcp.coeffs() *= -1.;
    previous_tcp_ = tcp;
    return (tcp * tool.orientation.conjugate()).normalized();
  }

  Target target(const Pose& wrist, double pos_scale, const Pose& tool) {
    const auto joint7 = joint7Orientation(wrist.orientation, tool);
    const Eigen::Vector3d position = robot_at_engage_.joint7.position +
        pos_scale * (wrist.position - wrist_at_engage_.position);
    return {{position, joint7}, {position + joint7 * tool.position, previous_tcp_}};
  }

 private:
  Pose wrist_at_engage_;
  Target robot_at_engage_;
  Eigen::Quaterniond previous_tcp_;
};

}  // namespace wheel_arm_abs_vel::chest_wrist
