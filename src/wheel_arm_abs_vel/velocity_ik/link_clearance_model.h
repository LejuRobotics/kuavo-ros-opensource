#pragma once

#include "model_pinocchio.h"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace velocity_ik {

struct CapsuleSpec {
  std::string link_name;
  Eigen::Vector3d p0{Eigen::Vector3d::Zero()};
  Eigen::Vector3d p1{Eigen::Vector3d::Zero()};
  double radius{0.05};
};

struct VerticalCylinderSpec {
  std::string link_name{"base_link"};
  Eigen::Vector3d center{0.0, 0.0, 0.19};
  double radius{0.37};
  double half_height{0.17};
};

struct ClearanceModelConfig {
  // Primary wheeled base cylinder (calibrated to biped_s400062/s62/s63 URDF r=0.37 m, z=[0.02, 0.36])
  VerticalCylinderSpec base_cylinder{"base_link", Eigen::Vector3d(0.0, 0.0, 0.19), 0.37, 0.17};

  // Additional body capsules attached to moving links (calibrated from URDF visual STL bboxes)
  std::vector<CapsuleSpec> body_capsules;

  // Arm capsules per arm (0=left, 1=right) checked against base cylinder & body capsules (full fingertip length)
  std::array<std::vector<CapsuleSpec>, 2> arm_capsules;

  // Optional arm-vs-opposite-arm capsules (0=left, 1=right): protects forearm tubes & wrist
  // actuator housings while leaving the distal ~11 cm claw/fingers free to touch for bimanual handover.
  // Falls back to arm_capsules if empty.
  std::array<std::vector<CapsuleSpec>, 2> arm_to_arm_capsules;

  // Required positive signed clearance margin for planning / feasibility [m]
  double min_clearance_margin{0.015};
  // Broadphase AABB skip threshold [m]
  double broadphase_margin{0.12};

  // Static CoM support box in base_link frame (4 swerve wheels at +/-0.2325 m)
  double com_x_min{-0.19};
  double com_x_max{0.19};
  double com_y_half{0.19};
  double payload_mass_kg{0.0};

  static ClearanceModelConfig kuavo5WDefault(int robot_version = 62,
                                             const std::string& ee_type = "qiangnao") {
    ClearanceModelConfig cfg;
    const int mod = robot_version % 100;
    const bool is_s63 = (mod == 63);
    // Base cylinder: URDF collision r=0.37, z=[0.02, 0.36]; S63 visual deck z_max=0.406, S62/400062 z_max=0.471
    cfg.base_cylinder = {"base_link", Eigen::Vector3d(0.0, 0.0, 0.19), 0.37, 0.17};
    cfg.body_capsules = {
        // Upper base pedestal / central leg-mount turret (visual z_max=0.471 S62/400062, 0.406 S63; capsule top = p1.z + r)
        {"base_link", Eigen::Vector3d(-0.04, 0.0, 0.32),
         Eigen::Vector3d(0.04, 0.0, is_s63 ? 0.30 : 0.36), 0.11},
        // Moving knee_link (missing URDF collision; visual leg_Link.STL [-0.564..0.095, +/-0.125, -0.072..0.282])
        {"knee_link", Eigen::Vector3d(0.0, 0.0, 0.05),
         Eigen::Vector3d(-0.465, 0.0, 0.183), 0.120},
        // Moving leg_link (missing URDF collision; visual waist_pitch_Link.STL [-0.100..0.583, +/-0.082, -0.100..0.230])
        {"leg_link", Eigen::Vector3d(0.0, 0.0, 0.04),
         Eigen::Vector3d(0.483, 0.0, 0.129), 0.090},
        // Torso waist_yaw_link (URDF cylinder r=0.15; leaves ~0.048m clearance for natural side-hanging arm at y=+/-0.253)
        {"waist_yaw_link", Eigen::Vector3d(0.0, 0.0, -0.04),
         Eigen::Vector3d(0.0, 0.0, 0.28), 0.150},
    };
    // Hand capsule tip/radius calibrated by end-effector family (default S62 + qiangnao)
    double hand_tip_z = -0.170;
    double hand_radius = 0.048;
    if (ee_type == "qiangnao" || ee_type == "qiangnao_touch" || ee_type == "revo2") {
      hand_tip_z = -0.175;
      hand_radius = 0.048;
    } else if (ee_type == "lejuclaw") {
      hand_tip_z = -0.170;
      hand_radius = 0.050;
    }
    cfg.arm_capsules[0] = {
        {"zarm_l4_link", Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(-0.02, 0.0, -0.233), 0.052},
        {"zarm_l7_link", Eigen::Vector3d(0.0, 0.0, -0.01), Eigen::Vector3d(0.0, 0.0, hand_tip_z), hand_radius},
    };
    cfg.arm_capsules[1] = {
        {"zarm_r4_link", Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(-0.02, 0.0, -0.233), 0.052},
        {"zarm_r7_link", Eigen::Vector3d(0.0, 0.0, -0.01), Eigen::Vector3d(0.0, 0.0, hand_tip_z), hand_radius},
    };
    cfg.arm_to_arm_capsules[0] = {
        {"zarm_l4_link", Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(-0.02, 0.0, -0.175), 0.042},
        {"zarm_l7_link", Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, -0.050), 0.030},
    };
    cfg.arm_to_arm_capsules[1] = {
        {"zarm_r4_link", Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(-0.02, 0.0, -0.175), 0.042},
        {"zarm_r7_link", Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, -0.050), 0.030},
    };
    if (is_s63) {
      cfg.com_x_min = -0.195;
      cfg.com_x_max = 0.195;
      cfg.com_y_half = 0.195;
    }
    return cfg;
  }

  // Calibrated 18-DoF fixed-base self-collision geometry (base_link origin is at z_world=+0.31m
  // in S62/S63 URDF, so real wheel-chassis deck z_world=[0.02..0.41m] is z_local=[-0.29..+0.10m]).
  // Protects bilateral arm-to-arm, arm-to-ribcage, and low-reach arm-to-chassis clearance without
  // phantom mid-air interference at table height (z_world=0.65..0.85m).
  static ClearanceModelConfig kuavo5WFixed18dDefault(int robot_version = 62,
                                                     const std::string& ee_type = "qiangnao") {
    ClearanceModelConfig cfg = kuavo5WDefault(robot_version, ee_type);
    cfg.base_cylinder = {"base_link", Eigen::Vector3d(0.0, 0.0, -0.10), 0.35, 0.19};
    cfg.body_capsules = {
        {"waist_yaw_link", Eigen::Vector3d(0.0, 0.0, -0.02),
         Eigen::Vector3d(0.0, 0.0, 0.26), 0.095},
    };
    for (int arm = 0; arm < 2; ++arm) {
      if (cfg.arm_capsules[arm].size() >= 2) {
        // Protect rigid forearm tube + wrist actuator/palm housing while leaving fingertips free
        // to meet within ~1-2 cm for bimanual object handover (双手交接).
        cfg.arm_capsules[arm][0].radius = 0.045;
        cfg.arm_capsules[arm][1].p0 = Eigen::Vector3d(0.0, 0.0, 0.0);
        cfg.arm_capsules[arm][1].p1 = Eigen::Vector3d(0.0, 0.0, -0.065);
        cfg.arm_capsules[arm][1].radius = 0.040;
      }
    }
    cfg.min_clearance_margin = 0.012;
    return cfg;
  }
};

struct ClearanceContact {
  bool valid{false};
  double signed_distance{std::numeric_limits<double>::infinity()};
  int arm_index{-1};
  const Frame* arm_frame{nullptr};
  const Frame* body_frame{nullptr};
  std::string arm_link_name;
  std::string body_link_name;
  Eigen::Vector3d arm_point_local{Eigen::Vector3d::Zero()};
  Eigen::Vector3d body_point_local{Eigen::Vector3d::Zero()};
  Eigen::Vector3d arm_point_world{Eigen::Vector3d::Zero()};
  Eigen::Vector3d body_point_world{Eigen::Vector3d::Zero()};
  // Unit normal pointing FROM body obstacle TOWARD arm primitive (in world frame)
  Eigen::Vector3d normal_world{Eigen::Vector3d::UnitX()};
};

static constexpr int kMaxActiveCbfContacts = 6;

struct ClearanceReport {
  double min_signed_distance{std::numeric_limits<double>::infinity()};
  bool collision_free{true};
  std::array<ClearanceContact, 2> worst_per_arm{};
  // Multi-contact smooth CBF set: all distinct link pairs within cbf_activation_m,
  // sorted ascending by signed_distance (eliminates 500 Hz single-contact active-set chattering!).
  std::array<ClearanceContact, kMaxActiveCbfContacts> active_contacts{};
  int active_contact_count{0};
  Eigen::Vector3d com_in_base{Eigen::Vector3d::Zero()};
  double com_margin_m{std::numeric_limits<double>::infinity()};
  bool com_supported{true};

  void pushActiveContact(const ClearanceContact& c) {
    if (!c.valid) return;
    int pos = active_contact_count;
    if (pos < kMaxActiveCbfContacts) {
      active_contacts[pos] = c;
      ++active_contact_count;
    } else if (c.signed_distance < active_contacts[kMaxActiveCbfContacts - 1].signed_distance) {
      pos = kMaxActiveCbfContacts - 1;
      active_contacts[pos] = c;
    } else {
      return;
    }
    while (pos > 0 && active_contacts[pos].signed_distance < active_contacts[pos - 1].signed_distance) {
      std::swap(active_contacts[pos], active_contacts[pos - 1]);
      --pos;
    }
  }
};

namespace detail {

// Exact closest points between two 3D line segments [a0, a1] and [b0, b1]
// (Christer Ericson, Real-Time Collision Detection, Section 5.1.9).
inline void closestPointsSegmentSegment(
    const Eigen::Vector3d& a0, const Eigen::Vector3d& a1,
    const Eigen::Vector3d& b0, const Eigen::Vector3d& b1,
    Eigen::Vector3d* pa, Eigen::Vector3d* pb) {
  const Eigen::Vector3d d1 = a1 - a0;
  const Eigen::Vector3d d2 = b1 - b0;
  const Eigen::Vector3d r = a0 - b0;
  const double a = d1.squaredNorm();
  const double e = d2.squaredNorm();
  const double f = d2.dot(r);
  constexpr double kEps = 1.0e-12;
  double s = 0.0, t = 0.0;

  if (a <= kEps && e <= kEps) {
    *pa = a0;
    *pb = b0;
    return;
  }
  if (a <= kEps) {
    s = 0.0;
    t = std::clamp(f / e, 0.0, 1.0);
  } else {
    const double c = d1.dot(r);
    if (e <= kEps) {
      t = 0.0;
      s = std::clamp(-c / a, 0.0, 1.0);
    } else {
      const double b = d1.dot(d2);
      const double denom = a * e - b * b;
      if (denom > kEps) {
        s = std::clamp((b * f - c * e) / denom, 0.0, 1.0);
      } else {
        s = 0.0;
      }
      t = (b * s + f) / e;
      if (t < 0.0) {
        t = 0.0;
        s = std::clamp(-c / a, 0.0, 1.0);
      } else if (t > 1.0) {
        t = 1.0;
        s = std::clamp((b - c) / a, 0.0, 1.0);
      }
    }
  }
  *pa = a0 + s * d1;
  *pb = b0 + t * d2;
}

// Signed distance from a 3D point p (expressed in cylinder local frame where cylinder
// is centered at `center`, axis = +Z, radius = R, half_height = H) to the cylinder.
// Also returns closest surface point on cylinder and outward unit normal.
inline double pointToVerticalCylinder(
    const Eigen::Vector3d& p,
    const Eigen::Vector3d& center,
    double radius,
    double half_height,
    Eigen::Vector3d* closest_on_cyl,
    Eigen::Vector3d* outward_normal) {
  const Eigen::Vector3d rel = p - center;
  const double rho = std::hypot(rel.x(), rel.y());
  const double dz = rel.z();
  const double d_rad = rho - radius;
  const double d_z = std::abs(dz) - half_height;

  Eigen::Vector2d rad_dir(1.0, 0.0);
  if (rho > 1.0e-9) {
    rad_dir = Eigen::Vector2d(rel.x() / rho, rel.y() / rho);
  }

  if (d_rad <= 0.0 && d_z <= 0.0) {
    // Point is INSIDE cylinder: push out along nearest face (radial wall vs top/bottom cap).
    if (d_z > d_rad) {
      // Closer to top or bottom cap
      const double sgn = (dz >= 0.0) ? 1.0 : -1.0;
      *closest_on_cyl = center + Eigen::Vector3d(rel.x(), rel.y(), sgn * half_height);
      *outward_normal = Eigen::Vector3d(0.0, 0.0, sgn);
      return d_z;  // negative
    } else {
      // Closer to radial wall
      *closest_on_cyl = center + Eigen::Vector3d(radius * rad_dir.x(), radius * rad_dir.y(), dz);
      *outward_normal = Eigen::Vector3d(rad_dir.x(), rad_dir.y(), 0.0);
      return d_rad;  // negative
    }
  }

  // Point is OUTSIDE cylinder: clamp radially and vertically to cylinder surface.
  const double clamped_rho = std::min(rho, radius);
  const double clamped_z = std::clamp(dz, -half_height, half_height);
  *closest_on_cyl = center + Eigen::Vector3d(clamped_rho * rad_dir.x(),
                                             clamped_rho * rad_dir.y(),
                                             clamped_z);
  const Eigen::Vector3d diff = p - *closest_on_cyl;
  const double dist = diff.norm();
  if (dist > 1.0e-9) {
    *outward_normal = diff / dist;
  } else {
    *outward_normal = (d_z >= d_rad)
        ? Eigen::Vector3d(0.0, 0.0, dz >= 0.0 ? 1.0 : -1.0)
        : Eigen::Vector3d(rad_dir.x(), rad_dir.y(), 0.0);
  }
  return dist;
}

// Minimum signed distance from segment [a0, a1] (in cylinder local frame) to vertical cylinder.
// Evaluates exact analytical candidates (endpoints, closest to Z-axis, cap plane crossings)
// plus uniform sub-samples so forearm/hand segments of length <= 0.25m are accurate to <0.5mm.
inline double segmentToVerticalCylinder(
    const Eigen::Vector3d& a0, const Eigen::Vector3d& a1,
    const Eigen::Vector3d& center, double radius, double half_height,
    double* best_t, Eigen::Vector3d* best_cyl_pt, Eigen::Vector3d* best_normal) {
  std::array<double, 12> ts{};
  int count = 0;
  auto push_t = [&](double t) {
    if (count < static_cast<int>(ts.size()) && std::isfinite(t)) {
      ts[count++] = std::clamp(t, 0.0, 1.0);
    }
  };
  // Uniform samples along segment (6 samples -> max spacing <= 0.04m)
  for (int k = 0; k <= 5; ++k) push_t(static_cast<double>(k) / 5.0);
  const Eigen::Vector3d d = a1 - a0;
  // Closest point in XY to cylinder Z-axis
  const double dxy2 = d.x() * d.x() + d.y() * d.y();
  if (dxy2 > 1.0e-12) {
    const double t_xy = -((a0.x() - center.x()) * d.x() + (a0.y() - center.y()) * d.y()) / dxy2;
    push_t(t_xy);
  }
  // Crossings with top & bottom cap planes
  if (std::abs(d.z()) > 1.0e-9) {
    push_t((center.z() + half_height - a0.z()) / d.z());
    push_t((center.z() - half_height - a0.z()) / d.z());
  }

  double best_dist = std::numeric_limits<double>::infinity();
  *best_t = 0.0;
  for (int k = 0; k < count; ++k) {
    const Eigen::Vector3d p = a0 + ts[k] * d;
    Eigen::Vector3d c_pt, n_out;
    const double dist = pointToVerticalCylinder(p, center, radius, half_height, &c_pt, &n_out);
    if (dist < best_dist) {
      best_dist = dist;
      *best_t = ts[k];
      *best_cyl_pt = c_pt;
      *best_normal = n_out;
    }
  }
  // One golden-section local refinement step around best_t for sub-millimeter precision
  double lo = std::max(0.0, *best_t - 0.12);
  double hi = std::min(1.0, *best_t + 0.12);
  for (int iter = 0; iter < 5; ++iter) {
    const double m1 = lo + 0.381966 * (hi - lo);
    const double m2 = lo + 0.618034 * (hi - lo);
    Eigen::Vector3d c1, n1, c2, n2;
    const double d1 = pointToVerticalCylinder(a0 + m1 * d, center, radius, half_height, &c1, &n1);
    const double d2 = pointToVerticalCylinder(a0 + m2 * d, center, radius, half_height, &c2, &n2);
    if (d1 < best_dist) { best_dist = d1; *best_t = m1; *best_cyl_pt = c1; *best_normal = n1; }
    if (d2 < best_dist) { best_dist = d2; *best_t = m2; *best_cyl_pt = c2; *best_normal = n2; }
    if (d1 < d2) hi = m2; else lo = m1;
  }
  return best_dist;
}

inline bool aabbSeparated(
    const Eigen::Vector3d& min_a, const Eigen::Vector3d& max_a,
    const Eigen::Vector3d& min_b, const Eigen::Vector3d& max_b,
    double margin) {
  return (max_a.x() + margin < min_b.x()) || (max_b.x() + margin < min_a.x()) ||
         (max_a.y() + margin < min_b.y()) || (max_b.y() + margin < min_a.y()) ||
         (max_a.z() + margin < min_b.z()) || (max_b.z() + margin < min_a.z());
}

}  // namespace detail

class LinkClearanceModel {
 public:
  explicit LinkClearanceModel(const ClearanceModelConfig& cfg = ClearanceModelConfig::kuavo5WDefault())
      : cfg_(cfg) {}

  void setConfig(const ClearanceModelConfig& cfg) { cfg_ = cfg; }
  const ClearanceModelConfig& config() const { return cfg_; }

  // Bind frame pointers once after ModelPinocchio::Finalize() for zero-allocation queries.
  void bind(const ModelPinocchio& model,
            const std::array<std::string, 2>& hand_tcp_names = {"zarm_l7_end_effector", "zarm_r7_end_effector"}) {
    base_frame_ = model.hasFrame(cfg_.base_cylinder.link_name)
        ? &model.GetFrameByName(cfg_.base_cylinder.link_name)
        : nullptr;
    body_frames_.clear();
    for (const auto& c : cfg_.body_capsules) {
      body_frames_.push_back(model.hasFrame(c.link_name) ? &model.GetFrameByName(c.link_name) : nullptr);
    }
    for (int arm = 0; arm < 2; ++arm) {
      arm_frames_[arm].clear();
      for (const auto& c : cfg_.arm_capsules[arm]) {
        arm_frames_[arm].push_back(model.hasFrame(c.link_name) ? &model.GetFrameByName(c.link_name) : nullptr);
      }
      arm_to_arm_frames_[arm].clear();
      const auto& a2a_specs = cfg_.arm_to_arm_capsules[arm].empty()
          ? cfg_.arm_capsules[arm]
          : cfg_.arm_to_arm_capsules[arm];
      for (const auto& c : a2a_specs) {
        arm_to_arm_frames_[arm].push_back(model.hasFrame(c.link_name) ? &model.GetFrameByName(c.link_name) : nullptr);
      }
      hand_tcp_frames_[arm] = model.hasFrame(hand_tcp_names[arm])
          ? &model.GetFrameByName(hand_tcp_names[arm])
          : nullptr;
    }
    robot_total_mass_ = model.totalMass();
    bound_ = true;
  }

  // Exact deterministic clearance of the wrist/hand capsule (rigidly attached to the
  // target TCP) against fixed base_link geometry (base cylinder + base_link capsules).
  // Independent of 18-DOF IK local minima.
  double evaluateWristCapsuleAgainstFixedBase(
      int arm,
      const Eigen::Vector3d& link7_pos_in_base,
      const Eigen::Matrix3d& link7_rot_in_base) const {
    if (arm < 0 || arm > 1 || cfg_.arm_capsules[arm].empty()) {
      return std::numeric_limits<double>::infinity();
    }
    const auto& hspec = cfg_.arm_capsules[arm].back();
    const Eigen::Vector3d a0_b = link7_pos_in_base + link7_rot_in_base * hspec.p0;
    const Eigen::Vector3d a1_b = link7_pos_in_base + link7_rot_in_base * hspec.p1;
    double best_t = 0.0;
    Eigen::Vector3d c_b, n_b;
    double min_sd = detail::segmentToVerticalCylinder(
        a0_b, a1_b, cfg_.base_cylinder.center, cfg_.base_cylinder.radius,
        cfg_.base_cylinder.half_height, &best_t, &c_b, &n_b) - hspec.radius;
    for (const auto& bspec : cfg_.body_capsules) {
      if (bspec.link_name != cfg_.base_cylinder.link_name) continue;
      Eigen::Vector3d pa, pb;
      detail::closestPointsSegmentSegment(a0_b, a1_b, bspec.p0, bspec.p1, &pa, &pb);
      const double sd = (pa - pb).norm() - (hspec.radius + bspec.radius);
      min_sd = std::min(min_sd, sd);
    }
    return min_sd;
  }

  ClearanceReport evaluate(
      const ModelPinocchio& model,
      const ModelContext& ctx,
      const std::array<bool, 2>& check_arm = {true, true},
      bool check_com = true,
      const std::array<bool, 2>& payload_arm = {true, true},
      double cbf_activation_m = 0.055) const {
    ClearanceReport report;
    if (!bound_) return report;

    // 1. Transform body capsules to world frame + compute their AABBs
    struct WorldCapsule {
      Eigen::Vector3d p0, p1, bmin, bmax;
      Pose pose;
      double r;
      const Frame* frame;
      const std::string* link;
    };
    std::vector<WorldCapsule> body_world;
    body_world.reserve(cfg_.body_capsules.size());
    for (size_t i = 0; i < cfg_.body_capsules.size(); ++i) {
      if (!body_frames_[i]) continue;
      const Pose T = body_frames_[i]->CalcPoseInWorld(ctx);
      const auto& spec = cfg_.body_capsules[i];
      WorldCapsule wc;
      wc.pose = T;
      wc.p0 = T.p + T.R.matrix() * spec.p0;
      wc.p1 = T.p + T.R.matrix() * spec.p1;
      wc.r = spec.radius;
      wc.bmin = wc.p0.cwiseMin(wc.p1).array() - wc.r;
      wc.bmax = wc.p0.cwiseMax(wc.p1).array() + wc.r;
      wc.frame = body_frames_[i];
      wc.link = &spec.link_name;
      body_world.push_back(wc);
    }

    Pose T_base;
    bool has_base = (base_frame_ != nullptr);
    Eigen::Vector3d base_cyl_bmin = Eigen::Vector3d::Zero();
    Eigen::Vector3d base_cyl_bmax = Eigen::Vector3d::Zero();
    if (has_base) {
      T_base = base_frame_->CalcPoseInWorld(ctx);
      const Eigen::Vector3d c_w = T_base.p + T_base.R.matrix() * cfg_.base_cylinder.center;
      const Eigen::Vector3d ext(cfg_.base_cylinder.radius, cfg_.base_cylinder.radius,
                                cfg_.base_cylinder.half_height);
      base_cyl_bmin = c_w - ext;
      base_cyl_bmax = c_w + ext;
    }

    // 2. Transform both arms' capsules to world frame once so arm-to-body AND bilateral
    //    arm-to-arm self-collision (even against a held/released opposite arm) are evaluated.
    std::array<std::vector<WorldCapsule>, 2> arm_world;
    std::array<std::vector<WorldCapsule>, 2> arm_to_arm_world;
    for (int arm = 0; arm < 2; ++arm) {
      arm_world[arm].reserve(cfg_.arm_capsules[arm].size());
      for (size_t i = 0; i < cfg_.arm_capsules[arm].size(); ++i) {
        if (!arm_frames_[arm][i]) continue;
        const Pose T_arm = arm_frames_[arm][i]->CalcPoseInWorld(ctx);
        const auto& aspec = cfg_.arm_capsules[arm][i];
        WorldCapsule wc;
        wc.pose = T_arm;
        wc.p0 = T_arm.p + T_arm.R.matrix() * aspec.p0;
        wc.p1 = T_arm.p + T_arm.R.matrix() * aspec.p1;
        wc.r = aspec.radius;
        wc.bmin = wc.p0.cwiseMin(wc.p1).array() - wc.r;
        wc.bmax = wc.p0.cwiseMax(wc.p1).array() + wc.r;
        wc.frame = arm_frames_[arm][i];
        wc.link = &aspec.link_name;
        arm_world[arm].push_back(wc);
      }
      const auto& a2a_specs = cfg_.arm_to_arm_capsules[arm].empty()
          ? cfg_.arm_capsules[arm]
          : cfg_.arm_to_arm_capsules[arm];
      arm_to_arm_world[arm].reserve(a2a_specs.size());
      for (size_t i = 0; i < a2a_specs.size(); ++i) {
        if (!arm_to_arm_frames_[arm][i]) continue;
        const Pose T_arm = arm_to_arm_frames_[arm][i]->CalcPoseInWorld(ctx);
        const auto& aspec = a2a_specs[i];
        WorldCapsule wc;
        wc.pose = T_arm;
        wc.p0 = T_arm.p + T_arm.R.matrix() * aspec.p0;
        wc.p1 = T_arm.p + T_arm.R.matrix() * aspec.p1;
        wc.r = aspec.radius;
        wc.bmin = wc.p0.cwiseMin(wc.p1).array() - wc.r;
        wc.bmax = wc.p0.cwiseMax(wc.p1).array() + wc.r;
        wc.frame = arm_to_arm_frames_[arm][i];
        wc.link = &aspec.link_name;
        arm_to_arm_world[arm].push_back(wc);
      }
    }

    // 3. Evaluate each arm primitive against base cylinder, body capsules, and opposite arm
    for (int arm = 0; arm < 2; ++arm) {
      if (!check_arm[arm]) continue;
      ClearanceContact worst;
      worst.arm_index = arm;
      const int other_arm = 1 - arm;
      for (const auto& aw : arm_world[arm]) {
        const Pose& T_arm = aw.pose;
        const Eigen::Vector3d& a0_w = aw.p0;
        const Eigen::Vector3d& a1_w = aw.p1;
        const Eigen::Vector3d& a_bmin = aw.bmin;
        const Eigen::Vector3d& a_bmax = aw.bmax;

        // 3a. Against base vertical cylinder
        if (has_base && !detail::aabbSeparated(a_bmin, a_bmax, base_cyl_bmin, base_cyl_bmax, cfg_.broadphase_margin)) {
          const Eigen::Matrix3d RbT = T_base.R.matrix().transpose();
          const Eigen::Vector3d a0_b = RbT * (a0_w - T_base.p);
          const Eigen::Vector3d a1_b = RbT * (a1_w - T_base.p);
          double best_t = 0.0;
          Eigen::Vector3d c_b, n_b;
          const double raw_d = detail::segmentToVerticalCylinder(
              a0_b, a1_b, cfg_.base_cylinder.center, cfg_.base_cylinder.radius,
              cfg_.base_cylinder.half_height, &best_t, &c_b, &n_b);
          const double sd = raw_d - aw.r;
          if (sd < worst.signed_distance || sd < cbf_activation_m) {
            ClearanceContact cc;
            cc.valid = true;
            cc.arm_index = arm;
            cc.signed_distance = sd;
            cc.arm_frame = aw.frame;
            cc.body_frame = base_frame_;
            cc.arm_link_name = *aw.link;
            cc.body_link_name = cfg_.base_cylinder.link_name;
            cc.arm_point_world = a0_w + best_t * (a1_w - a0_w);
            cc.arm_point_local = T_arm.R.matrix().transpose() * (cc.arm_point_world - T_arm.p);
            cc.body_point_local = c_b;
            cc.body_point_world = T_base.p + T_base.R.matrix() * c_b;
            cc.normal_world = (T_base.R.matrix() * n_b).normalized();
            if (sd < worst.signed_distance) worst = cc;
            if (sd < cbf_activation_m) report.pushActiveContact(cc);
          }
        }

        // 3b. Against moving body capsules (base pedestal, knee_link, leg_link, torso)
        for (const auto& bw : body_world) {
          if (detail::aabbSeparated(a_bmin, a_bmax, bw.bmin, bw.bmax, cfg_.broadphase_margin)) {
            continue;
          }
          Eigen::Vector3d pa, pb;
          detail::closestPointsSegmentSegment(a0_w, a1_w, bw.p0, bw.p1, &pa, &pb);
          const Eigen::Vector3d diff = pa - pb;
          const double center_dist = diff.norm();
          const double sd = center_dist - (aw.r + bw.r);
          if (sd < worst.signed_distance || sd < cbf_activation_m) {
            ClearanceContact cc;
            cc.valid = true;
            cc.arm_index = arm;
            cc.signed_distance = sd;
            cc.arm_frame = aw.frame;
            cc.body_frame = bw.frame;
            cc.arm_link_name = *aw.link;
            cc.body_link_name = *bw.link;
            cc.arm_point_world = pa;
            cc.body_point_world = pb;
            cc.arm_point_local = T_arm.R.matrix().transpose() * (pa - T_arm.p);
            cc.body_point_local = bw.pose.R.matrix().transpose() * (pb - bw.pose.p);
            cc.normal_world = (center_dist > 1.0e-9) ? (diff / center_dist).eval() : Eigen::Vector3d::UnitX();
            if (sd < worst.signed_distance) worst = cc;
            if (sd < cbf_activation_m) report.pushActiveContact(cc);
          }
        }

      }
      // 3c. Against opposite arm capsules (forearm-forearm, forearm-wrist, wrist-wrist;
      //     leaves distal claw fingertips free to meet for bimanual contact/handover)
      for (const auto& aw : arm_to_arm_world[arm]) {
        const Pose& T_arm = aw.pose;
        for (const auto& ow : arm_to_arm_world[other_arm]) {
          if (detail::aabbSeparated(aw.bmin, aw.bmax, ow.bmin, ow.bmax, cfg_.broadphase_margin)) {
            continue;
          }
          Eigen::Vector3d pa, pb;
          detail::closestPointsSegmentSegment(aw.p0, aw.p1, ow.p0, ow.p1, &pa, &pb);
          const Eigen::Vector3d diff = pa - pb;
          const double center_dist = diff.norm();
          const double sd = center_dist - (aw.r + ow.r);
          const bool emit_a2a = (arm == 0 || !check_arm[0]);
          if (sd < worst.signed_distance || (emit_a2a && sd < cbf_activation_m)) {
            ClearanceContact cc;
            cc.valid = true;
            cc.arm_index = arm;
            cc.signed_distance = sd;
            cc.arm_frame = aw.frame;
            cc.body_frame = ow.frame;
            cc.arm_link_name = *aw.link;
            cc.body_link_name = *ow.link;
            cc.arm_point_world = pa;
            cc.body_point_world = pb;
            cc.arm_point_local = T_arm.R.matrix().transpose() * (pa - T_arm.p);
            cc.body_point_local = ow.pose.R.matrix().transpose() * (pb - ow.pose.p);
            cc.normal_world = (center_dist > 1.0e-9)
                ? (diff / center_dist).eval()
                : Eigen::Vector3d(0.0, arm == 0 ? 1.0 : -1.0, 0.0);
            if (sd < worst.signed_distance) worst = cc;
            if (emit_a2a && sd < cbf_activation_m) report.pushActiveContact(cc);
          }
        }
      }
      report.worst_per_arm[arm] = worst;
      if (worst.valid && worst.signed_distance < report.min_signed_distance) {
        report.min_signed_distance = worst.signed_distance;
      }
    }

    report.collision_free = (report.min_signed_distance >= cfg_.min_clearance_margin);

    // 3. Static CoM wheel-support polygon margin check (including optional payload mass)
    if (check_com && has_base) {
      Eigen::Vector3d com_b = model.centerOfMassInFrame(ctx, *base_frame_);
      if (cfg_.payload_mass_kg > 1.0e-6 && robot_total_mass_ > 1.0e-3) {
        const int active_hands = (payload_arm[0] && hand_tcp_frames_[0] ? 1 : 0) +
                                 (payload_arm[1] && hand_tcp_frames_[1] ? 1 : 0);
        if (active_hands > 0) {
          const double per_hand_mass = cfg_.payload_mass_kg / static_cast<double>(active_hands);
          Eigen::Vector3d weighted = robot_total_mass_ * com_b;
          double total_m = robot_total_mass_;
          for (int arm = 0; arm < 2; ++arm) {
            if (!payload_arm[arm] || !hand_tcp_frames_[arm]) continue;
            const Eigen::Vector3d hp = hand_tcp_frames_[arm]->CalcPose(ctx, *base_frame_).p;
            weighted += per_hand_mass * hp;
            total_m += per_hand_mass;
          }
          com_b = weighted / total_m;
        }
      }
      report.com_in_base = com_b;
      const double mx = std::min(report.com_in_base.x() - cfg_.com_x_min,
                                 cfg_.com_x_max - report.com_in_base.x());
      const double my = cfg_.com_y_half - std::abs(report.com_in_base.y());
      report.com_margin_m = std::min(mx, my);
      report.com_supported = (report.com_margin_m >= 0.0);
    }
    return report;
  }

 private:
  ClearanceModelConfig cfg_;
  bool bound_{false};
  double robot_total_mass_{0.0};
  const Frame* base_frame_{nullptr};
  std::vector<const Frame*> body_frames_;
  std::array<std::vector<const Frame*>, 2> arm_frames_;
  std::array<std::vector<const Frame*>, 2> arm_to_arm_frames_;
  std::array<const Frame*, 2> hand_tcp_frames_{{nullptr, nullptr}};
};

}  // namespace velocity_ik
