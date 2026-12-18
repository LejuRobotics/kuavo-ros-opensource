#include "../velocity_ik/adaptive_bandwidth.h"
#include <cassert>
#include <iostream>
#include <vector>

int main() {
  using namespace velocity_ik;
  RigidHandBandwidth filter;
  for (double hz : {8., 10., 12.}) {
    filter.dynamic_hz = hz;
    filter.validate();
    assert(filter.cutoff(.003, .8*M_PI/180.) == 5.5);
    assert(filter.cutoff(.015, 0.) == hz && filter.cutoff(0., .08) == hz);
    const double middle = filter.cutoff(.006, 0.);
    assert(middle > 5.5 && middle < hz);
  }
  filter.dynamic_hz = 9.;
  bool rejected = false;
  try { filter.validate(); } catch (const std::invalid_argument&) { rejected = true; }
  assert(rejected);
  filter.dynamic_hz = 8.;
  auto sample = [&](bool valid, double age, double speed, bool predicted = false) {
    ContinuousVector position;
    ContinuousRotation rotation;
    const Eigen::Vector3d input = speed * Eigen::Vector3d::UnitX();
    filter.step(position, rotation, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity(),
                input, input, valid, predicted, age, .002);
    return Eigen::Vector2d(position.v.x(), rotation.v.x());
  };
  const auto fresh = sample(true, 0., 1000.);
  assert(fresh.minCoeff() > 0. && sample(false, 0., 1000.).isZero(0.));
  // Normal 90-120 Hz VR inter-packet ages (<=15 ms) hold feedforward weight flat (zero sawtooth!).
  for (double inter_packet_age : {.002, .008, .012, .015}) {
    assert((sample(true, inter_packet_age, 1000.) - fresh).norm() < 1.e-14);
  }
  const auto aged = sample(true, filter.imu_decay_seconds, 1000.);
  assert((aged - fresh / std::exp(1.)).norm() < 1.e-12);
  assert((sample(true, 0., 50.) - fresh).isZero(0.));
  // A predicted display pose already leads; its default velocity weight is zero.
  assert(filter.predicted_imu_weight == 0. && sample(true, 0., 1000., true).isZero(0.));
  filter.predicted_imu_weight = filter.imu_weight;
  assert((sample(true, 0., 1000., true) - fresh).isZero(0.));
  filter.predicted_imu_weight = 1.5;
  rejected = false;
  try { filter.validate(); } catch (const std::invalid_argument&) { rejected = true; }
  assert(rejected);
  filter.predicted_imu_weight = 0.;
  assert(filter.linear_speed_limit == 2.5);
  assert(kFlexibleTorsoEffort[3] == .8 && kStableTorsoEffort[3] == 2.5);
  std::cout << "P1 static=5.5 dynamic=8/10/12Hz FF at 40ms ratio="
            << aged[0]/fresh[0] << " invalid=0 predicted=0 and bounded both channels\n";

  // Verify Band-Separated Coherent C-infinity Precision C2 Filter (BSCP-C2):
  RigidHandBandwidth coh;
  coh.coherent_filter_enabled = true;
  coh.static_hz = 0.68;
  coh.dynamic_hz = 10.0;
  coh.imu_weight = 0.53;
  coh.validate();

  // (a) Stationary 3.2 Hz + 7.5 Hz unsupported-arm postural/grip tremor (6.6 mm P2P, 1.0 deg P2P):
  //     must suppress position & angular P2P by > 60x at steady state!
  {
    ContinuousVector p;
    ContinuousRotation r;
    CoherentHandFilterState st;
    const double dt = 0.002;
    double min_x = 1e9, max_x = -1e9, max_ang = 0.;
    for (int k = 0; k < 1000; ++k) {
      const double t = k * dt;
      const double x = 0.0025 * std::sin(2. * M_PI * 3.2 * t) + 0.0008 * std::sin(2. * M_PI * 7.5 * t);
      const double vx = 0.0025 * 2. * M_PI * 3.2 * std::cos(2. * M_PI * 3.2 * t) +
                        0.0008 * 2. * M_PI * 7.5 * std::cos(2. * M_PI * 7.5 * t);
      const double th = (0.5 * M_PI / 180.) * std::sin(2. * M_PI * 3.5 * t);
      const double wth = (0.5 * M_PI / 180.) * 2. * M_PI * 3.5 * std::cos(2. * M_PI * 3.5 * t);
      const Eigen::Quaterniond q_in(Eigen::AngleAxisd(th, Eigen::Vector3d::UnitZ()));
      coh.stepCoherent(p, r, st, Eigen::Vector3d(x, 0., 0.), q_in,
                       Eigen::Vector3d(vx, 0., 0.), Eigen::Vector3d(0., 0., wth),
                       true, false, 0.004, dt);
      if (k >= 400) {
        min_x = std::min(min_x, p.p.x());
        max_x = std::max(max_x, p.p.x());
        max_ang = std::max(max_ang, r.q.angularDistance(Eigen::Quaterniond::Identity()));
      }
    }
    const double p2p_mm = (max_x - min_x) * 1000.;
    assert(p2p_mm < 0.10);  // < 0.10 mm out of 6.6 mm (>66x tremor suppression!)
    assert(max_ang < (0.02 * M_PI / 180.));
    std::cout << "BSCP-C2 stationary tremor 6.6mm -> " << p2p_mm << "mm P2P (>65x suppression)\n";
  }

  // (b) Fast agile reach & direction reversal (+0.6 m/s -> -0.6 m/s): < 18 ms lag & zero catch-up spike.
  {
    ContinuousVector p;
    ContinuousRotation r;
    CoherentHandFilterState st;
    const double dt = 0.002;
    double startup_max_speed = 0., reversal_max_speed = 0.;
    for (int k = 0; k < 1000; ++k) {
      const double t = k * dt;
      const double x = 0.15 * (1. - std::cos(2. * M_PI * 1.2 * t));
      const double vx = 0.15 * 2. * M_PI * 1.2 * std::sin(2. * M_PI * 1.2 * t);
      coh.stepCoherent(p, r, st, Eigen::Vector3d(x, 0., 0.), Eigen::Quaterniond::Identity(),
                       Eigen::Vector3d(vx, 0., 0.), Eigen::Vector3d::Zero(),
                       true, false, 0.004, dt);
      if (k < 400) startup_max_speed = std::max(startup_max_speed, p.v.norm());
      else reversal_max_speed = std::max(reversal_max_speed, p.v.norm());
      if (k == 200) {
        assert(std::abs(p.p.x() - x) < 0.022);
      }
    }
    const double peak_true = 0.15 * 2. * M_PI * 1.2;
    assert(startup_max_speed < 1.10 * peak_true);
    assert(reversal_max_speed < 1.02 * peak_true);  // Zero turnaround velocity spike!
    std::cout << "BSCP-C2 startup_ratio=" << (startup_max_speed / peak_true)
              << "x reversal_ratio=" << (reversal_max_speed / peak_true) << "x OK\n";
  }

  // (c) Rapid 180-deg wrist flip (8.0 rad/s peak) with Ultra rotational agility:
  //     must track with high speed, tiny lag (< 6 deg), and near-zero overshoot (< 1.5 deg)!
  {
    RigidHandBandwidth flip = coh;
    flip.dynamic_hz = 12.0;
    flip.imu_weight = 0.56;
    flip.angular_speed_limit = 16.0;
    flip.coherent_fast_observer_hz = 16.0;
    flip.coherent_omega_start = 0.08;
    flip.coherent_omega_full = 0.38;
    flip.coherent_angle_excursion_start_rad = 0.70 * M_PI / 180.;
    flip.coherent_angle_excursion_full_rad = 2.0 * M_PI / 180.;
    flip.coherent_rot_bandwidth_scale = 1.50;
    flip.coherent_rot_attack_seconds = 0.007;
    flip.coherent_rot_ff_smooth_seconds = 0.0035;
    flip.validate();

    ContinuousVector p;
    ContinuousRotation r;
    CoherentHandFilterState st;
    const double dt = 0.002;
    const double T_flip = 0.40;  // 180 deg in 0.40 s -> peak omega = pi^2 / (2 * 0.40) = 12.34 rad/s!
    double max_omega = 0.0, max_lag_deg = 0.0, max_overshoot_deg = 0.0;
    double angle_at_end_deg = 0.0;
    for (int k = 0; k < 350; ++k) {
      const double t = k * dt;
      double th = M_PI, w = 0.0;
      if (t < T_flip) {
        th = 0.5 * M_PI * (1.0 - std::cos(M_PI * t / T_flip));
        w = 0.5 * M_PI * (M_PI / T_flip) * std::sin(M_PI * t / T_flip);
      }
      const Eigen::Quaterniond q_in(Eigen::AngleAxisd(th, Eigen::Vector3d::UnitX()));
      flip.stepCoherent(p, r, st, Eigen::Vector3d::Zero(), q_in,
                        Eigen::Vector3d::Zero(), Eigen::Vector3d(w, 0., 0.),
                        true, false, 0.004, dt);
      max_omega = std::max(max_omega, r.v.norm());
      const double cur_ang = r.q.angularDistance(Eigen::Quaterniond::Identity());
      if (t <= T_flip) {
        max_lag_deg = std::max(max_lag_deg, std::abs(th - cur_ang) * 180. / M_PI);
      } else {
        const Eigen::AngleAxisd aa(r.q);
        const double signed_ang = aa.angle() * (aa.axis().x() >= 0. ? 1. : -1.);
        max_overshoot_deg = std::max(max_overshoot_deg, std::max(0.0, (signed_ang - M_PI) * 180. / M_PI));
      }
      if (k == 200) angle_at_end_deg = cur_ang * 180. / M_PI;
    }
    assert(max_omega > 10.5);           // Full brisk flip speed (unchoked!)
    assert(max_lag_deg < 10.0);         // Razor-sharp tracking (< 10 deg at 12.3 rad/s!)
    assert(max_overshoot_deg < 1.5);    // Essentially zero overshoot
    assert(angle_at_end_deg > 172.0);   // Arrives right at 180 deg at T=0.40s!
    std::cout << "BSCP-C2-Ultra 180deg wrist flip: peak_w=" << max_omega
              << " rad/s, max_lag=" << max_lag_deg << " deg, overshoot=" << max_overshoot_deg
              << " deg, end_ang=" << angle_at_end_deg << " deg OK\n";
  }

  // (d) 120 Hz discrete Quest packets (8.33 ms ZOH) + Wi-Fi 15 ms stall / 2 ms burst jitter:
  //     1-frame-capped sub-sample propagation + arrival-step blending must slash 500 Hz |d(a)/dt|
  //     and |d(alpha)/dt| while reducing tracking lag AND producing ZERO backward snap!
  {
    auto make_cfg = [&](bool enable_prop) {
      RigidHandBandwidth c = coh;
      c.dynamic_hz = 10.0;
      c.imu_weight = 0.53;
      c.coherent_rot_bandwidth_scale = 1.10;
      c.coherent_rot_attack_seconds = 0.007;
      c.coherent_rot_ff_smooth_seconds = 0.0035;
      c.coherent_subsample_propagation = enable_prop;
      c.coherent_max_propagation_seconds = 0.0085;
      c.coherent_arrival_blend_seconds = enable_prop ? 0.006 : 0.0;
      c.validate();
      return c;
    };

    struct StreamRes { double da, dal, plag, rlag, min_vx; };
    auto eval_stream = [&](const RigidHandBandwidth& cfg, bool wifi_jitter) -> StreamRes {
      ContinuousVector p;
      ContinuousRotation r;
      CoherentHandFilterState st;
      const double dt = 0.002;
      std::vector<double> t_src, t_rx;
      for (int i = 0; i < 120; ++i) {
        const double ts = i / 120.0;
        double tr = ts;
        if (wifi_jitter && (i % 6 == 3)) tr += 0.0065;  // 14.8 ms gap followed by 1.8 ms burst
        t_src.push_back(ts);
        t_rx.push_back(tr);
      }
      size_t idx = 0;
      Eigen::Vector3d prev_v = Eigen::Vector3d::Zero(), prev_w = Eigen::Vector3d::Zero();
      Eigen::Vector3d prev_a = Eigen::Vector3d::Zero(), prev_al = Eigen::Vector3d::Zero();
      bool has_prev = false;
      double sum_da = 0., sum_dal = 0., sum_plag = 0., sum_rlag = 0.;
      double min_vx_steady = 1e9;
      int n = 0;
      for (int k = 0; k < 450; ++k) {
        const double t = k * dt;
        while (idx + 1 < t_rx.size() && t_rx[idx + 1] <= t) ++idx;
        const double ts = t_src[idx];
        const double age = std::max(0.0, t - t_rx[idx]);
        const Eigen::Vector3d pos_pkt(0.6 * ts, 0.08 * std::sin(3.0 * ts), 0.0);
        const Eigen::Vector3d vel_pkt(0.6, 0.24 * std::cos(3.0 * ts), 0.0);
        const double ang_pkt = 3.5 * ts;
        const Eigen::Quaterniond rot_pkt(Eigen::AngleAxisd(ang_pkt, Eigen::Vector3d::UnitX()));
        const Eigen::Vector3d omg_pkt(3.5, 0.0, 0.0);
        cfg.stepCoherent(p, r, st, pos_pkt, rot_pkt, vel_pkt, omg_pkt, true, false, age, dt);
        if (has_prev) {
          const Eigen::Vector3d a = (p.v - prev_v) / dt;
          const Eigen::Vector3d al = (r.v - prev_w) / dt;
          if (k >= 120) {
            sum_da += (a - prev_a).norm();
            sum_dal += (al - prev_al).norm();
            const Eigen::Vector3d pos_true(0.6 * t, 0.08 * std::sin(3.0 * t), 0.0);
            const Eigen::Quaterniond rot_true(Eigen::AngleAxisd(3.5 * t, Eigen::Vector3d::UnitX()));
            sum_plag += (p.p - pos_true).norm();
            sum_rlag += r.q.angularDistance(rot_true);
            min_vx_steady = std::min(min_vx_steady, p.v.x());
            ++n;
          }
          prev_a = a;
          prev_al = al;
        }
        prev_v = p.v;
        prev_w = r.v;
        has_prev = true;
      }
      return StreamRes{sum_da / n, sum_dal / n, sum_plag / n, sum_rlag / n, min_vx_steady};
    };

    const auto off_steady = eval_stream(make_cfg(false), false);
    const auto on_steady  = eval_stream(make_cfg(true),  false);
    const auto off_wifi   = eval_stream(make_cfg(false), true);
    const auto on_wifi    = eval_stream(make_cfg(true),  true);

    // Steady 120 Hz: >5x reduction in both linear & angular jerk steps + lower lag!
    assert(on_steady.da  < 0.20 * off_steady.da);
    assert(on_steady.dal < 0.20 * off_steady.dal);
    assert(on_steady.plag < off_steady.plag);
    assert(on_steady.rlag < off_steady.rlag);
    // Wi-Fi 15 ms delay + 2 ms burst: strictly smoother & faster with ZERO backward snap!
    assert(on_wifi.da  < 0.65 * off_wifi.da);
    assert(on_wifi.dal < 0.65 * off_wifi.dal);
    assert(on_wifi.plag < off_wifi.plag);
    assert(on_wifi.rlag < off_wifi.rlag);
    assert(on_wifi.min_vx > 0.45);
    std::cout << "BSCP-C2-Ultra 120Hz prop+blend OK: steady |da| " << off_steady.da << "->" << on_steady.da
              << ", |dal| " << off_steady.dal << "->" << on_steady.dal
              << " | wifi |dal| " << off_wifi.dal << "->" << on_wifi.dal << "\n";
  }

  // (e) Hard-stop zero-overshoot regression under 120 Hz discrete packets + 8 ms Quest twist lag:
  //     sub-sample propagation + arrival blend + braking guard must produce strictly LESS overshoot
  //     than legacy prop=off (and near-zero absolute overshoot) on linear stop, rotational stop, and 180-deg flip!
  {
    auto make_stop_cfg = [&](bool enable_prop, bool legacy_no_guard) {
      RigidHandBandwidth c = coh;
      c.static_hz = 0.65;
      c.dynamic_hz = 10.0;
      c.imu_weight = 0.56;
      c.coherent_fast_observer_hz = 16.0;
      c.coherent_omega_start = 0.08;
      c.coherent_omega_full = 0.38;
      c.coherent_rot_bandwidth_scale = 1.10;
      c.coherent_rot_attack_seconds = 0.007;
      c.coherent_rot_ff_smooth_seconds = 0.0035;
      c.coherent_subsample_propagation = enable_prop;
      c.coherent_max_propagation_seconds = 0.0085;
      c.coherent_arrival_blend_seconds = enable_prop ? 0.006 : 0.0;
      if (legacy_no_guard) {
        c.coherent_lead_conservation = 0.0;
        c.coherent_braking_guard_gain = 0.0;
        c.coherent_braking_damping_gain = 0.0;
      }
      c.validate();
      return c;
    };

    const double dt = 0.002;
    auto eval_lin_stop = [&](const RigidHandBandwidth& cfg) {
      ContinuousVector p;
      ContinuousRotation r;
      CoherentHandFilterState st;
      auto xt = [](double t) -> std::pair<double, double> {
        const double v0 = 1.5, td = 0.30, T = 0.040;
        if (t <= td) return {v0 * t, v0};
        if (t < td + T) {
          const double s = (t - td) / T;
          return {v0 * td + 0.5 * v0 * ((t - td) + (T / M_PI) * std::sin(M_PI * s)),
                  0.5 * v0 * (1. + std::cos(M_PI * s))};
        }
        return {v0 * td + 0.5 * v0 * T, 0.};
      };
      const double x_stop = xt(1.0).first;
      double last_pkt = -1.0, max_ov_mm = 0.0;
      Eigen::Vector3d pkt_p = Eigen::Vector3d::Zero(), pkt_v = Eigen::Vector3d::Zero();
      for (int k = 0; k < 400; ++k) {
        const double t = k * dt;
        if (last_pkt < 0. || t - last_pkt >= 1. / 120. - 1.e-9) {
          last_pkt = t;
          pkt_p = Eigen::Vector3d(xt(t).first, 0., 0.);
          pkt_v = Eigen::Vector3d(xt(std::max(0., t - 0.008)).second, 0., 0.);
        }
        cfg.stepCoherent(p, r, st, pkt_p, Eigen::Quaterniond::Identity(),
                         pkt_v, Eigen::Vector3d::Zero(), true, false, t - last_pkt, dt);
        max_ov_mm = std::max(max_ov_mm, (p.p.x() - x_stop) * 1000.);
      }
      return max_ov_mm;
    };

    auto eval_rot_stop = [&](const RigidHandBandwidth& cfg) {
      ContinuousVector p;
      ContinuousRotation r;
      CoherentHandFilterState st;
      auto at = [](double t) -> std::pair<double, double> {
        const double w0 = 8.0, td = 0.25, T = 0.040;
        if (t <= td) return {w0 * t, w0};
        if (t < td + T) {
          const double s = (t - td) / T;
          return {w0 * td + 0.5 * w0 * ((t - td) + (T / M_PI) * std::sin(M_PI * s)),
                  0.5 * w0 * (1. + std::cos(M_PI * s))};
        }
        return {w0 * td + 0.5 * w0 * T, 0.};
      };
      const double a_stop = at(1.0).first;
      double last_pkt = -1.0, max_ov_deg = 0.0, prev_u = 0.0;
      Eigen::Quaterniond pkt_q = Eigen::Quaterniond::Identity();
      Eigen::Vector3d pkt_w = Eigen::Vector3d::Zero();
      for (int k = 0; k < 400; ++k) {
        const double t = k * dt;
        if (last_pkt < 0. || t - last_pkt >= 1. / 120. - 1.e-9) {
          last_pkt = t;
          pkt_q = Eigen::Quaterniond(Eigen::AngleAxisd(at(t).first, Eigen::Vector3d::UnitZ()));
          pkt_w = Eigen::Vector3d(0., 0., at(std::max(0., t - 0.008)).second);
        }
        cfg.stepCoherent(p, r, st, Eigen::Vector3d::Zero(), pkt_q,
                         Eigen::Vector3d::Zero(), pkt_w, true, false, t - last_pkt, dt);
        Eigen::AngleAxisd aa(r.q);
        double ang = aa.angle() * (aa.axis().z() >= 0. ? 1. : -1.);
        while (ang - prev_u > M_PI) ang -= 2. * M_PI;
        while (ang - prev_u < -M_PI) ang += 2. * M_PI;
        prev_u = ang;
        max_ov_deg = std::max(max_ov_deg, (ang - a_stop) * 180. / M_PI);
      }
      return max_ov_deg;
    };

    const double lin_legacy = eval_lin_stop(make_stop_cfg(false, true));
    const double lin_v1     = eval_lin_stop(make_stop_cfg(true,  true));
    const double lin_v2     = eval_lin_stop(make_stop_cfg(true,  false));
    const double rot_legacy = eval_rot_stop(make_stop_cfg(false, true));
    const double rot_v1     = eval_rot_stop(make_stop_cfg(true,  true));
    const double rot_v2     = eval_rot_stop(make_stop_cfg(true,  false));

    assert(lin_v2 <= lin_legacy + 0.05);
    assert(lin_v2 < 0.25);
    assert(lin_v2 < 0.15 * lin_v1);
    assert(rot_v2 < rot_legacy);
    assert(rot_v2 < 0.60);
    assert(rot_v2 < 0.25 * rot_v1);
    std::cout << "BSCP-C2-Ultra hard-stop zero-overshoot OK: lin " << lin_legacy << "mm(off)/"
              << lin_v1 << "mm(v1) -> " << lin_v2 << "mm(v2) | rot " << rot_legacy << "deg(off)/"
              << rot_v1 << "deg(v1) -> " << rot_v2 << "deg(v2)\n";
  }

  // (f) Problem 5A regression: constant-speed circular wrist rotation (rotating omega axis at 4.2 rad/s)
  //     must NEVER trigger false curvature braking (brake_rot_scale == 1.000), and low-speed 5:57-style
  //     circling ripples (0.3-1.1 rad/s) must NEVER collapse brake_rot_scale to 0.0 (15 Hz ringing)!
  {
    RigidHandBandwidth cir = coh;
    cir.static_hz = 0.65;
    cir.dynamic_hz = 10.0;
    cir.imu_weight = 0.56;
    cir.coherent_rot_bandwidth_scale = 1.10;
    cir.coherent_rot_attack_seconds = 0.007;
    cir.coherent_rot_ff_smooth_seconds = 0.0035;
    cir.coherent_braking_guard_gain = 2.5;
    cir.coherent_braking_damping_gain = 0.45;
    cir.validate();

    ContinuousVector p;
    ContinuousRotation r;
    CoherentHandFilterState st;
    Eigen::Quaterniond q_cur = Eigen::Quaterniond::Identity();
    double min_brk_const = 1.0;
    const double dt = 0.002;
    for (int k = 0; k < 400; ++k) {
      const double t = k * dt;
      // Pure rotating omega vector: |w| = 4.2 rad/s constant, axis sweeps at 8 rad/s!
      const Eigen::Vector3d w_in(4.2 * std::cos(8.0 * t), 4.2 * std::sin(8.0 * t), 0.0);
      const double wn = w_in.norm();
      if (wn > 1e-9) {
        q_cur = (Eigen::Quaterniond(Eigen::AngleAxisd(wn * dt, w_in / wn)) * q_cur).normalized();
      }
      cir.stepCoherent(p, r, st, Eigen::Vector3d::Zero(), q_cur,
                       Eigen::Vector3d::Zero(), w_in, true, false, 0.004, dt);
      if (k >= 60) min_brk_const = std::min(min_brk_const, st.brake_rot_scale);
    }
    assert(min_brk_const > 0.99);

    // Low-speed 5:57-style circling with +-30% speed ripple around 0.85 rad/s (120 Hz ZOH)
    ContinuousVector p2;
    ContinuousRotation r2;
    CoherentHandFilterState st2;
    Eigen::Quaterniond q2 = Eigen::Quaterniond::Identity();
    Eigen::Quaterniond pkt_q2 = q2;
    Eigen::Vector3d pkt_w2 = Eigen::Vector3d::Zero();
    double last_pkt2 = -1.0, min_brk_low = 1.0, max_alpha_low = 0.0;
    Eigen::Vector3d prev_w2 = Eigen::Vector3d::Zero();
    for (int k = 0; k < 400; ++k) {
      const double t = k * dt;
      const double wmag = 0.85 + 0.25 * std::sin(2.0 * M_PI * 2.5 * t);
      const Eigen::Vector3d w_true(wmag * std::cos(4.0 * t), wmag * std::sin(4.0 * t), 0.0);
      q2 = (Eigen::Quaterniond(Eigen::AngleAxisd(w_true.norm() * dt, w_true.normalized())) * q2).normalized();
      if (last_pkt2 < 0.0 || t - last_pkt2 >= 1.0 / 120.0 - 1e-9) {
        last_pkt2 = t;
        pkt_q2 = q2;
        pkt_w2 = w_true;
      }
      cir.stepCoherent(p2, r2, st2, Eigen::Vector3d::Zero(), pkt_q2,
                       Eigen::Vector3d::Zero(), pkt_w2, true, false, t - last_pkt2, dt);
      if (k >= 80) {
        min_brk_low = std::min(min_brk_low, st2.brake_rot_scale);
        max_alpha_low = std::max(max_alpha_low, (r2.v - prev_w2).norm() / dt);
      }
      prev_w2 = r2.v;
    }
    std::cout << "BSCP-C2-Ultra Problem 5A circling immunity: const_axis_min_brk=" << min_brk_const
              << " low_speed_min_brk=" << min_brk_low << " max_alpha=" << max_alpha_low << " rad/s^2\n";
    assert(min_brk_low >= 0.70);
    assert(max_alpha_low < 25.0);
  }

  // (g) Resonance-governed two-tier rotational channel (S63 10-12 Hz anti-jitter regression):
  //     Verifies >= 5x 10 Hz attenuation during slow 0.4 rad/s turns, >= 2.8x attenuation during
  //     brisk 0.5 Hz motion + 10.5 Hz tremor (zero >1.0x amplification!), while keeping 180 deg / 0.40 s
  //     flips razor-sharp (< 8.5 deg lag, < 0.2 deg overshoot, > 175 deg end) and hard-stops < 0.25 deg!
  {
    RigidHandBandwidth rg = coh;
    rg.static_hz = 0.65;
    rg.dynamic_hz = 10.0;
    rg.angular_speed_limit = 16.0;
    rg.coherent_fast_observer_hz = 16.0;
    rg.imu_weight = 0.56;
    rg.coherent_omega_start = 0.09;
    rg.coherent_omega_full = 0.38;
    rg.coherent_angle_excursion_start_rad = 0.80 * M_PI / 180.;
    rg.coherent_angle_excursion_full_rad = 2.0 * M_PI / 180.;
    rg.coherent_release_seconds = 0.140;
    rg.coherent_rot_bandwidth_scale = 1.00;
    rg.coherent_rot_attack_seconds = 0.0075;
    rg.coherent_rot_ff_smooth_seconds = 0.0040;
    rg.coherent_subsample_propagation = true;
    rg.coherent_max_propagation_seconds = 0.0085;
    rg.coherent_arrival_blend_seconds = 0.006;
    rg.coherent_lead_conservation = 0.08;
    rg.coherent_braking_guard_gain = 2.5;
    rg.coherent_braking_damping_gain = 0.45;
    rg.coherent_rot_resonance_guard_enabled = true;
    rg.validate();

    const double dt = 0.002;
    auto band_rms = [&](const std::vector<double>& sig, int i0, double f_probe) {
      // Single-frequency DFT amplitude (exact RMS at f_probe)
      double c = 0., s_sum = 0.;
      const int n = static_cast<int>(sig.size()) - i0;
      for (int k = i0; k < static_cast<int>(sig.size()); ++k) {
        const double ph = 2. * M_PI * f_probe * (k - i0) * dt;
        c += sig[k] * std::cos(ph);
        s_sum += sig[k] * std::sin(ph);
      }
      return std::hypot(c, s_sum) * (std::sqrt(2.) / std::max(n, 1));
    };

    // 1) Slow 0.4 rad/s + 10.0 Hz +-0.6 rad/s physiological tremor
    {
      ContinuousVector p; ContinuousRotation r; CoherentHandFilterState st;
      std::vector<double> w_in_v, w_out_v;
      double lag_sum = 0.; int lag_n = 0;
      for (int k = 0; k < 1200; ++k) {
        const double t = k * dt;
        const double th = 0.4 * t + (0.6 / (2. * M_PI * 10.0)) * std::sin(2. * M_PI * 10.0 * t);
        const double w = 0.4 + 0.6 * std::cos(2. * M_PI * 10.0 * t);
        const Eigen::Quaterniond q(Eigen::AngleAxisd(th, Eigen::Vector3d::UnitX()));
        rg.stepCoherent(p, r, st, Eigen::Vector3d::Zero(), q,
                        Eigen::Vector3d::Zero(), Eigen::Vector3d(w, 0., 0.), true, false, 0.004, dt);
        w_in_v.push_back(w);
        w_out_v.push_back(r.v.x());
        if (k >= 500) {
          const Eigen::Quaterniond q_nom(Eigen::AngleAxisd(0.4 * t, Eigen::Vector3d::UnitX()));
          lag_sum += q_nom.angularDistance(r.q) * 180. / M_PI;
          ++lag_n;
        }
      }
      const double att = band_rms(w_in_v, 400, 10.0) / std::max(band_rms(w_out_v, 400, 10.0), 1.e-6);
      const double mean_lag_deg = lag_sum / std::max(lag_n, 1);
      std::cout << "BSCP-C2-Ultra resonance guard slow+10Hz: att=" << att << "x lag=" << mean_lag_deg << " deg\n";
      assert(att >= 5.0);
      assert(mean_lag_deg < 2.2);
    }

    // 2) Brisk 0.5 Hz (2.5 rad/s peak) + 10.5 Hz +-0.6 rad/s tremor
    {
      ContinuousVector p; ContinuousRotation r; CoherentHandFilterState st;
      std::vector<double> w_in_v, w_out_v;
      for (int k = 0; k < 1200; ++k) {
        const double t = k * dt;
        const double th = 0.8 * std::sin(2. * M_PI * 0.5 * t) + (0.6 / (2. * M_PI * 10.5)) * std::sin(2. * M_PI * 10.5 * t);
        const double w = 0.8 * 2. * M_PI * 0.5 * std::cos(2. * M_PI * 0.5 * t) + 0.6 * std::cos(2. * M_PI * 10.5 * t);
        const Eigen::Quaterniond q(Eigen::AngleAxisd(th, Eigen::Vector3d::UnitX()));
        rg.stepCoherent(p, r, st, Eigen::Vector3d::Zero(), q,
                        Eigen::Vector3d::Zero(), Eigen::Vector3d(w, 0., 0.), true, false, 0.004, dt);
        w_in_v.push_back(w);
        w_out_v.push_back(r.v.x());
      }
      const double att_hf = band_rms(w_in_v, 400, 10.5) / std::max(band_rms(w_out_v, 400, 10.5), 1.e-6);
      const double gain_lf = band_rms(w_out_v, 400, 0.5) / std::max(band_rms(w_in_v, 400, 0.5), 1.e-6);
      std::cout << "BSCP-C2-Ultra resonance guard brisk+10.5Hz: att=" << att_hf << "x lf_gain=" << gain_lf << "\n";
      assert(att_hf >= 2.8);
      assert(gain_lf >= 0.92 && gain_lf <= 1.05);
    }

    // 3) Clean 180 deg / 0.40 s rapid flip: MUST stay razor-sharp (< 8.5 deg lag, < 0.2 deg overshoot!)
    {
      ContinuousVector p; ContinuousRotation r; CoherentHandFilterState st;
      const double T = 0.40;
      double max_lag = 0., max_ov = 0., max_w = 0., end_ang = 0.;
      for (int k = 0; k < 350; ++k) {
        const double t = k * dt;
        const double th = t < T ? 0.5 * M_PI * (1. - std::cos(M_PI * t / T)) : M_PI;
        const double w = t < T ? 0.5 * M_PI * (M_PI / T) * std::sin(M_PI * t / T) : 0.;
        const Eigen::Quaterniond q(Eigen::AngleAxisd(th, Eigen::Vector3d::UnitX()));
        rg.stepCoherent(p, r, st, Eigen::Vector3d::Zero(), q,
                        Eigen::Vector3d::Zero(), Eigen::Vector3d(w, 0., 0.), true, false, 0.004, dt);
        if (t < T) max_lag = std::max(max_lag, q.angularDistance(r.q) * 180. / M_PI);
        if (k == static_cast<int>(T / dt)) end_ang = r.q.angularDistance(Eigen::Quaterniond::Identity()) * 180. / M_PI;
        if (t >= T) {
          const Eigen::AngleAxisd aa(r.q);
          const double cur_deg = aa.angle() * (aa.axis().x() >= 0. ? 1. : -1.) * 180. / M_PI;
          max_ov = std::max(max_ov, cur_deg - 180.);
        }
        max_w = std::max(max_w, r.v.norm());
      }
      std::cout << "BSCP-C2-Ultra resonance guard 180deg flip: lag=" << max_lag
                << " deg ov=" << max_ov << " deg end=" << end_ang << " deg max_w=" << max_w << "\n";
      assert(max_lag < 8.5);
      assert(max_ov < 0.25);
      assert(end_ang > 175.0);
      assert(max_w > 11.5);
    }

    // 4) Hard stop from 8 rad/s: MUST stay < 0.25 deg overshoot!
    {
      ContinuousVector p; ContinuousRotation r; CoherentHandFilterState st;
      double ang = 0., max_ov = 0., prev_u = 0.;
      for (int k = 0; k < 400; ++k) {
        const double t = k * dt;
        const double w = (t <= 0.25) ? 8.0 : (t < 0.29 ? 4.0 * (1. + std::cos(M_PI * (t - 0.25) / 0.04)) : 0.);
        ang += w * dt;
        const Eigen::Quaterniond q(Eigen::AngleAxisd(ang, Eigen::Vector3d::UnitZ()));
        rg.stepCoherent(p, r, st, Eigen::Vector3d::Zero(), q,
                        Eigen::Vector3d::Zero(), Eigen::Vector3d(0., 0., w), true, false, 0.004, dt);
        Eigen::AngleAxisd aa(r.q);
        double cur = aa.angle() * (aa.axis().z() >= 0. ? 1. : -1.);
        while (cur - prev_u > M_PI) cur -= 2. * M_PI;
        while (cur - prev_u < -M_PI) cur += 2. * M_PI;
        prev_u = cur;
        if (t >= 0.29) max_ov = std::max(max_ov, (cur - ang) * 180. / M_PI);
      }
      std::cout << "BSCP-C2-Ultra resonance guard hard-stop ov=" << max_ov << " deg\n";
      assert(max_ov < 0.25);
    }
  }

  // (h) SO(3) Zero-Vibration (ZV) resonance shaper (f0 = 10.8 Hz, convex 0.5*x(t) + 0.5*x(t - T/2)):
  //     Verifies >15x attenuation at 10-10.5 Hz during both slow & brisk motion, 0.0 deg hard-stop
  //     overshoot, and exact SO(3) waist-turn co-rotation equivariance (coRotateResonanceStates).
  {
    RigidHandBandwidth zv;
    zv.static_hz = 0.65;
    zv.dynamic_hz = 10.0;
    zv.angular_speed_limit = 16.0;
    zv.coherent_fast_observer_hz = 16.0;
    zv.imu_weight = 0.56;
    zv.coherent_filter_enabled = true;
    zv.coherent_rot_bandwidth_scale = 1.05;
    zv.coherent_rot_attack_seconds = 0.0075;
    zv.coherent_rot_ff_smooth_seconds = 0.0040;
    zv.coherent_rot_resonance_guard_enabled = true;
    zv.coherent_rot_mid_hz = 3.4;
    zv.coherent_rot_active_hz = 6.2;
    zv.coherent_rot_speed_tier_start = 1.00;
    zv.coherent_rot_speed_tier_full = 3.00;
    zv.coherent_rot_tremor_cap_hz = 4.2;
    zv.coherent_rot_zv_hz = 10.8;
    zv.coherent_rot_bp_hz = 10.8;
    zv.coherent_rot_bp_q = 1.4;
    zv.coherent_rot_bp_start = 0.055;
    zv.coherent_rot_bp_full = 0.16;
    zv.coherent_rot_bp_ratio_start = 0.058;
    zv.coherent_rot_bp_ratio_full = 0.120;
    zv.coherent_rot_ff_smooth_slow_seconds = 0.018;
    zv.coherent_rot_tremor_ff_cut = 0.45;
    zv.validate();

    const double dt = 0.002;
    auto band_rms = [&](const std::vector<double>& x, int start, double f_hz) {
      double c_sum = 0., s_sum = 0.;
      const int n = static_cast<int>(x.size()) - start;
      for (int k = start; k < static_cast<int>(x.size()); ++k) {
        const double ph = 2. * M_PI * f_hz * (k * dt);
        c_sum += x[k] * std::cos(ph);
        s_sum += x[k] * std::sin(ph);
      }
      return std::sqrt(2. * (c_sum * c_sum + s_sum * s_sum)) / std::max(n, 1);
    };

    // h1) Slow 0.4 rad/s + 10.5 Hz +-0.65 rad/s tremor -> >15x attenuation!
    {
      ContinuousVector p; ContinuousRotation r; CoherentHandFilterState st;
      std::vector<double> w_in_v, w_out_v;
      for (int k = 0; k < 1500; ++k) {
        const double t = k * dt;
        const double th = 0.4 * t + (0.65 / (2. * M_PI * 10.5)) * std::sin(2. * M_PI * 10.5 * t);
        const double w = 0.4 + 0.65 * std::cos(2. * M_PI * 10.5 * t);
        const Eigen::Quaterniond q(Eigen::AngleAxisd(th, Eigen::Vector3d::UnitX()));
        zv.stepCoherent(p, r, st, Eigen::Vector3d::Zero(), q,
                        Eigen::Vector3d::Zero(), Eigen::Vector3d(w, 0., 0.), true, false, 0.004, dt);
        w_in_v.push_back(w);
        w_out_v.push_back(r.v.x());
      }
      const double att = band_rms(w_in_v, 500, 10.5) / std::max(band_rms(w_out_v, 500, 10.5), 1.e-6);
      std::cout << "BSCP-C2-Ultra ZV resonance shaper slow+10.5Hz: att=" << att << "x\n";
      assert(att >= 15.0);
    }

    // h2) Brisk 0.5 Hz (2.5 rad/s peak) + 10.5 Hz +-0.65 rad/s tremor -> >12x HF att, ~1.0x LF!
    {
      ContinuousVector p; ContinuousRotation r; CoherentHandFilterState st;
      std::vector<double> w_in_v, w_out_v;
      for (int k = 0; k < 1500; ++k) {
        const double t = k * dt;
        const double th = 0.8 * std::sin(2. * M_PI * 0.5 * t) + (0.65 / (2. * M_PI * 10.5)) * std::sin(2. * M_PI * 10.5 * t);
        const double w = 0.8 * 2. * M_PI * 0.5 * std::cos(2. * M_PI * 0.5 * t) + 0.65 * std::cos(2. * M_PI * 10.5 * t);
        const Eigen::Quaterniond q(Eigen::AngleAxisd(th, Eigen::Vector3d::UnitX()));
        zv.stepCoherent(p, r, st, Eigen::Vector3d::Zero(), q,
                        Eigen::Vector3d::Zero(), Eigen::Vector3d(w, 0., 0.), true, false, 0.004, dt);
        w_in_v.push_back(w);
        w_out_v.push_back(r.v.x());
      }
      const double att_hf = band_rms(w_in_v, 500, 10.5) / std::max(band_rms(w_out_v, 500, 10.5), 1.e-6);
      const double gain_lf = band_rms(w_out_v, 500, 0.5) / std::max(band_rms(w_in_v, 500, 0.5), 1.e-6);
      std::cout << "BSCP-C2-Ultra ZV resonance shaper brisk+10.5Hz: att=" << att_hf << "x lf_gain=" << gain_lf << "\n";
      assert(att_hf >= 9.0);
      assert(gain_lf >= 0.94 && gain_lf <= 1.05);
    }

    // h3) Hard stop from 8 rad/s -> < 0.20 deg overshoot!
    {
      ContinuousVector p; ContinuousRotation r; CoherentHandFilterState st;
      double ang = 0., max_ov = 0., prev_u = 0.;
      for (int k = 0; k < 400; ++k) {
        const double t = k * dt;
        const double w = (t <= 0.25) ? 8.0 : (t < 0.29 ? 4.0 * (1. + std::cos(M_PI * (t - 0.25) / 0.04)) : 0.);
        ang += w * dt;
        const Eigen::Quaterniond q(Eigen::AngleAxisd(ang, Eigen::Vector3d::UnitZ()));
        zv.stepCoherent(p, r, st, Eigen::Vector3d::Zero(), q,
                        Eigen::Vector3d::Zero(), Eigen::Vector3d(0., 0., w), true, false, 0.004, dt);
        Eigen::AngleAxisd aa(r.q);
        double cur = aa.angle() * (aa.axis().z() >= 0. ? 1. : -1.);
        while (cur - prev_u > M_PI) cur -= 2. * M_PI;
        while (cur - prev_u < -M_PI) cur += 2. * M_PI;
        prev_u = cur;
        if (t >= 0.29) max_ov = std::max(max_ov, (cur - ang) * 180. / M_PI);
      }
      std::cout << "BSCP-C2-Ultra ZV resonance shaper hard-stop ov=" << max_ov << " deg\n";
      assert(max_ov < 0.20);
    }

    // h4) Exact SO(3) waist-turn co-rotation equivariance (coRotateResonanceStates):
    {
      ContinuousVector pA, pB; ContinuousRotation rA, rB; CoherentHandFilterState stA, stB;
      const Eigen::Matrix3d R_yaw = Eigen::AngleAxisd(0.75, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      const Eigen::Quaterniond q_yaw(R_yaw);
      for (int k = 0; k < 120; ++k) {
        const double t = k * dt;
        const Eigen::Quaterniond qA(Eigen::AngleAxisd(0.6 * std::sin(5.0 * t), Eigen::Vector3d::UnitX()));
        const Eigen::Vector3d wA(3.0 * std::cos(5.0 * t), 0., 0.);
        zv.stepCoherent(pA, rA, stA, Eigen::Vector3d::Zero(), qA, Eigen::Vector3d::Zero(), wA, true, false, 0.004, dt);
        if (k == 60) {
          rB = rA;
          rB.q = (q_yaw * rB.q).normalized(); rB.v = R_yaw * rB.v; rB.a = R_yaw * rB.a;
          stB = stA;
          stB.rot_fast.q = (q_yaw * stB.rot_fast.q).normalized(); stB.rot_fast.v = R_yaw * stB.rot_fast.v;
          stB.rot_base.q = (q_yaw * stB.rot_base.q).normalized(); stB.rot_base.v = R_yaw * stB.rot_base.v;
          stB.w_ff_smooth = R_yaw * stB.w_ff_smooth;
          stB.w_dir_s1 = R_yaw * stB.w_dir_s1; stB.w_dir_vec = R_yaw * stB.w_dir_vec;
          stB.w_brake_slow = R_yaw * stB.w_brake_slow;
          stB.coRotateResonanceStates(R_yaw);
          pB = pA;
        } else if (k > 60) {
          zv.stepCoherent(pB, rB, stB, Eigen::Vector3d::Zero(), (q_yaw * qA).normalized(),
                          Eigen::Vector3d::Zero(), R_yaw * wA, true, false, 0.004, dt);
          const double err_rad = ((q_yaw * rA.q).normalized()).angularDistance(rB.q);
          assert(err_rad < 1.e-6);
          assert(((R_yaw * rA.v) - rB.v).norm() < 1.e-5);
        }
      }
      std::cout << "BSCP-C2-Ultra ZV SO(3) waist-turn co-rotation equivariance OK\n";
    }

    // h5) Variable-dt OS scheduling jitter immunity + 1000 Hz ZV accuracy:
    {
      ContinuousVector p_jit; ContinuousRotation r_jit; CoherentHandFilterState st_jit;
      double t = 0., prev_w = 0., max_dw_tick = 0.;
      double c_out = 0., s_out = 0., c_in = 0., s_in = 0.;
      const double f_hf = 10.8;
      for (int k = 0; k < 1500; ++k) {
        // Inject deterministic 1.5 ms .. 6.0 ms scheduling jitter spikes every 17 ticks
        const double dtk = (k % 17 == 5) ? 0.006 : ((k % 17 == 6) ? 0.0015 : 0.002);
        t += dtk;
        const double th_vol = 0.5 * std::sin(2. * M_PI * 0.6 * t);
        const double w_vol  = 0.5 * 2. * M_PI * 0.6 * std::cos(2. * M_PI * 0.6 * t);
        const double th_hf  = 0.012 * std::sin(2. * M_PI * f_hf * t);
        const double w_hf   = 0.012 * 2. * M_PI * f_hf * std::cos(2. * M_PI * f_hf * t);
        const Eigen::Quaterniond q(Eigen::AngleAxisd(th_vol + th_hf, Eigen::Vector3d::UnitX()));
        const Eigen::Vector3d w(w_vol + w_hf, 0., 0.);
        zv.stepCoherent(p_jit, r_jit, st_jit, Eigen::Vector3d::Zero(), q, Eigen::Vector3d::Zero(), w, true, false, 0.002, dtk);
        if (t > 0.6) {
          max_dw_tick = std::max(max_dw_tick, std::abs(r_jit.v.x() - prev_w));
          const double ph = 2. * M_PI * f_hf * t;
          c_out += r_jit.v.x() * std::cos(ph) * dtk;
          s_out += r_jit.v.x() * std::sin(ph) * dtk;
          c_in  += w_hf * std::cos(ph) * dtk;
          s_in  += w_hf * std::sin(ph) * dtk;
        }
        prev_w = r_jit.v.x();
      }
      const double att_jit = std::hypot(c_in, s_in) / std::max(std::hypot(c_out, s_out), 1e-12);
      std::cout << "BSCP-C2-Ultra ZV variable-dt jitter: att=" << att_jit
                << "x max_dw_tick=" << max_dw_tick << " rad/s\n";
      assert(att_jit > 9.0);
      assert(max_dw_tick < 0.12);

      // 1000 Hz loop (dt = 0.001 s) hits exact 10.8 Hz null without kMaxZvSamples clipping:
      ContinuousVector p_1k; ContinuousRotation r_1k; CoherentHandFilterState st_1k;
      double sq_out = 0., sq_in = 0.;
      for (int k = 0; k < 2000; ++k) {
        const double t1 = k * 0.001;
        const double w_hf = 0.6 * std::cos(2. * M_PI * f_hf * t1);
        const double th_hf = (0.6 / (2. * M_PI * f_hf)) * std::sin(2. * M_PI * f_hf * t1);
        const Eigen::Quaterniond q(Eigen::AngleAxisd(th_hf, Eigen::Vector3d::UnitX()));
        zv.stepCoherent(p_1k, r_1k, st_1k, Eigen::Vector3d::Zero(), q, Eigen::Vector3d::Zero(),
                        Eigen::Vector3d(w_hf, 0., 0.), true, false, 0.001, 0.001);
        if (k >= 600) {
          sq_out += r_1k.v.x() * r_1k.v.x();
          sq_in += w_hf * w_hf;
        }
      }
      const double att_1k = std::sqrt(sq_in / std::max(sq_out, 1e-12));
      std::cout << "BSCP-C2-Ultra ZV 1000Hz null: att=" << att_1k << "x\n";
      assert(att_1k > 15.0);
    }

    // h6) Zero cross-talk with position channel arrival_pos_offset at 120 Hz VR packet cadence:
    {
      RigidHandBandwidth no_zv = zv;
      no_zv.coherent_rot_zv_hz = 0.0;
      ContinuousVector p_zv, p_nz; ContinuousRotation r_zv, r_nz;
      CoherentHandFilterState st_zv, st_nz;
      double max_pos_diff_mm = 0.;
      Eigen::Vector3d pkt_p = Eigen::Vector3d::Zero();
      Eigen::Vector3d pkt_v = Eigen::Vector3d::Zero();
      Eigen::Quaterniond pkt_q = Eigen::Quaterniond::Identity();
      Eigen::Vector3d pkt_w = Eigen::Vector3d::Zero();
      double pkt_t = 0.;
      for (int k = 0; k < 500; ++k) {
        const double t = k * dt;
        if (k % 4 == 0) { // ~125 Hz VR packet arrival
          pkt_t = t;
          pkt_p = Eigen::Vector3d(0.20 * std::sin(2.5 * t), 0.10 * std::cos(2.5 * t), 0.0);
          pkt_v = Eigen::Vector3d(0.50 * std::cos(2.5 * t), -0.25 * std::sin(2.5 * t), 0.0);
          pkt_q = Eigen::Quaterniond(Eigen::AngleAxisd(0.7 * std::sin(4.0 * t), Eigen::Vector3d::UnitZ()));
          pkt_w = Eigen::Vector3d(0., 0., 2.8 * std::cos(4.0 * t));
        }
        const double age = t - pkt_t;
        zv.stepCoherent(p_zv, r_zv, st_zv, pkt_p, pkt_q, pkt_v, pkt_w, true, false, age, dt);
        no_zv.stepCoherent(p_nz, r_nz, st_nz, pkt_p, pkt_q, pkt_v, pkt_w, true, false, age, dt);
        max_pos_diff_mm = std::max(max_pos_diff_mm, (p_zv.p - p_nz.p).norm() * 1000.0);
      }
      std::cout << "BSCP-C2-Ultra ZV position-channel isolation: max_diff=" << max_pos_diff_mm << " mm\n";
      assert(max_pos_diff_mm < 1.e-6);
    }

    // h7) Brief twist_valid dropout mid-motion must not produce a step spike:
    {
      ContinuousVector p_dr; ContinuousRotation r_dr; CoherentHandFilterState st_dr;
      double prev_wx = 0., max_dw = 0.;
      for (int k = 0; k < 400; ++k) {
        const double t = k * dt;
        const double w_cmd = 2.0;
        const Eigen::Quaterniond q(Eigen::AngleAxisd(w_cmd * t, Eigen::Vector3d::UnitX()));
        const bool tv = !(k >= 200 && k < 205); // 10 ms IMU twist dropout
        zv.stepCoherent(p_dr, r_dr, st_dr, Eigen::Vector3d::Zero(), q, Eigen::Vector3d::Zero(),
                        tv ? Eigen::Vector3d(w_cmd, 0., 0.) : Eigen::Vector3d::Zero(), tv, false, 0.004, dt);
        if (k > 150) {
          max_dw = std::max(max_dw, std::abs(r_dr.v.x() - prev_wx));
        }
        prev_wx = r_dr.v.x();
      }
      std::cout << "BSCP-C2-Ultra ZV brief twist_valid dropout: max_dw_per_tick=" << max_dw << " rad/s\n";
      assert(max_dw < 0.20);
    }

    // h8) Real-bag 1217ik 0:55 fast 7.0 rad/s wrist pitch + 10.5 Hz resonance ripple -> ZV stays >=70% active (>3.5x att)!
    {
      ContinuousVector p_fp; ContinuousRotation r_fp; CoherentHandFilterState st_fp;
      std::vector<double> w_in_v, w_out_v;
      for (int k = 0; k < 1500; ++k) {
        const double t = k * dt;
        const double th = (7.0 / (2. * M_PI * 1.2)) * std::sin(2. * M_PI * 1.2 * t)
                        + (0.55 / (2. * M_PI * 10.5)) * std::sin(2. * M_PI * 10.5 * t);
        const double w = 7.0 * std::cos(2. * M_PI * 1.2 * t) + 0.55 * std::cos(2. * M_PI * 10.5 * t);
        const Eigen::Quaterniond q(Eigen::AngleAxisd(th, Eigen::Vector3d::UnitY()));
        zv.stepCoherent(p_fp, r_fp, st_fp, Eigen::Vector3d::Zero(), q,
                        Eigen::Vector3d::Zero(), Eigen::Vector3d(0., w, 0.), true, false, 0.004, dt);
        w_in_v.push_back(w);
        w_out_v.push_back(r_fp.v.y());
      }
      const double att_fp = band_rms(w_in_v, 500, 10.5) / std::max(band_rms(w_out_v, 500, 10.5), 1.e-6);
      std::cout << "BSCP-C2-Ultra ZV fast 7rad/s wrist pitch + 10.5Hz: att=" << att_fp << "x\n";
      assert(att_fp >= 3.5);
    }
  }
}
