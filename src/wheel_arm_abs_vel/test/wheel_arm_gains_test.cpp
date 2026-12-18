#include <wheel_arm_abs_vel/common/wheel_arm_gains.h>
#include <cassert>
#include <vector>
#include <iostream>
struct Settings {
  std::vector<int> joint_kp, joint_kd, vr_joint_kp, vr_joint_kd;
  std::vector<double> ruiwo_kp, ruiwo_kd, vr_ruiwo_kp, vr_ruiwo_kd;
};
template<class F> void rejects(F f) {
  bool rejected=false; try { f(); } catch (const std::runtime_error&) { rejected=true; }
  assert(rejected);
}
int main() {
  for (int v : {62, 63, 210062, 300062, 310062, 400062, 400063}) {
    assert(HighlyDynamic::isWheelArmS62Family(v));
    for (bool rigid : {false, true}) for (bool overshoot : {false, true}) {
      Settings s;
      s.ruiwo_kp.assign(14, 230); s.ruiwo_kd.assign(14, 12);
      s.vr_ruiwo_kp.assign(14, 160); s.vr_ruiwo_kd.assign(14, 30);
      HighlyDynamic::configureWheelArmJ3(s,v,true,rigid,overshoot,250.,18.);
      const bool historical = !rigid && !overshoot && v == 62;
      for (auto j : {2,9}) {
        assert(s.ruiwo_kp[j] == (overshoot ? 250 : historical ? 256 : 230));
        assert(s.ruiwo_kd[j] == (overshoot ? 18 : historical ? 10 : 12));
        assert(s.vr_ruiwo_kp[j] == (overshoot ? 250 : historical ? 256 : 160));
        assert(s.vr_ruiwo_kd[j] == (historical ? 10 : 30));
      }
    }
  }
  for (int v : {0, 61, 64, 200062, 300063, 500062})
    assert(!HighlyDynamic::isWheelArmS62Family(v));
  for (bool mixed : {false, true}) for (bool empty_vr : {false, true}) {
    std::vector<int> drivers(20, 1); // EC=0, RUIWO=1
    for (int i=0; i<4; ++i) drivers[i]=0;
    if (mixed) drivers[4]=drivers[11]=0; // 60/61: J1 is EtherCAT.
    const int ec=mixed?6:4, rw=20-ec;
    Settings s{{}, {}, {}, {}, {}, {}, {}, {}};
    s.joint_kp.assign(ec, 777); s.joint_kd.assign(ec, 888);
    s.ruiwo_kp.assign(rw, 99); s.ruiwo_kd.assign(rw, 9);
    if (!empty_vr) {
      s.vr_joint_kp.assign(ec, 666); s.vr_joint_kd.assign(ec, 555);
      s.vr_ruiwo_kp.assign(rw, 88); s.vr_ruiwo_kd.assign(rw, 8);
    }
    HighlyDynamic::applyWheelArmGains(s,drivers,4,14,0,1);
    const double kp[]={250,210,250,180,120,120,120};
    const double kd[]={20,10,18,10,6,6,6};
    for (bool vr : {false,true}) {
      int ei=0,ri=0;
      for (int i=0;i<20;++i) {
        const double p=drivers[i]==0?(vr?s.vr_joint_kp[ei]:s.joint_kp[ei]):
                                       (vr?s.vr_ruiwo_kp[ri]:s.ruiwo_kp[ri]);
        const double d=drivers[i]==0?(vr?s.vr_joint_kd[ei]:s.joint_kd[ei]):
                                       (vr?s.vr_ruiwo_kd[ri]:s.ruiwo_kd[ri]);
        if(i>=4 && i<18) {assert(p==kp[(i-4)%7]);assert(d==kd[(i-4)%7]);}
        else if(i<4) {assert(p==((vr&&!empty_vr)?666:777));assert(d==((vr&&!empty_vr)?555:888));}
        else {assert(p==((vr&&!empty_vr)?88:99));assert(d==((vr&&!empty_vr)?8:9));}
        if(drivers[i]==0) ++ei; else ++ri;
      }
    }
    auto invalid=s; invalid.vr_ruiwo_kd.pop_back(); const auto before=invalid;
    rejects([&]{HighlyDynamic::applyWheelArmGains(invalid,drivers,4,14,0,1);});
    assert(invalid.joint_kp==before.joint_kp && invalid.ruiwo_kd==before.ruiwo_kd);
    rejects([&]{HighlyDynamic::applyWheelArmGains(s,drivers,4,12,0,1);});
    rejects([&]{HighlyDynamic::applyWheelArmGains(s,drivers,-1,14,0,1);});
    auto bad_driver=drivers; bad_driver[4]=2;
    rejects([&]{HighlyDynamic::applyWheelArmGains(s,bad_driver,4,14,0,1);});
  }
  for (bool has_vr : {false, true}) {
    Settings s;
    s.ruiwo_kp.assign(16, 250);
    s.ruiwo_kd.assign(16, 18);
    if (has_vr) {
      s.vr_ruiwo_kp.assign(16, 150);
      s.vr_ruiwo_kd.assign(16, 30);
    }
    HighlyDynamic::applyS62PhysicalJ3Gains(s);
    for (std::size_t i = 0; i < 16; ++i) {
      const bool j3 = i == 2 || i == 9;
      assert(s.ruiwo_kp.at(i) == (j3 ? 256 : 250));
      assert(s.ruiwo_kd.at(i) == (j3 ? 10 : 18));
      if (has_vr) {
        assert(s.vr_ruiwo_kp.at(i) == (j3 ? 256 : 150));
        assert(s.vr_ruiwo_kd.at(i) == (j3 ? 10 : 30));
      }
    }
    assert(s.vr_ruiwo_kp.empty() == !has_vr);
    assert(s.vr_ruiwo_kd.empty() == !has_vr);
  }
  // Issue 4+: configureRigidWristDamping applies J5 (112/7.5) and J6/J7 (96/8.2) ONLY on physical S62-family rigid profiles.
  for (int v : {62, 63, 300062, 400062, 400063, 61}) {
    for (bool physical : {false, true}) {
      for (bool rigid : {false, true}) {
        Settings s;
        s.ruiwo_kp = {250,210,250,180,120,120,120, 250,210,250,180,120,120,120, 50,50};
        s.ruiwo_kd = {20,10,18,10,6,6,6, 20,10,18,10,6,6,6, 3,3};
        s.vr_ruiwo_kp = s.ruiwo_kp;
        s.vr_ruiwo_kd = s.ruiwo_kd;
        HighlyDynamic::configureRigidWristDamping(s, v, physical, rigid);
        const bool expected = physical && rigid && HighlyDynamic::isWheelArmS62Family(v);
        for (std::size_t j = 0; j < 16; ++j) {
          const bool j5 = (j == 4 || j == 11);
          const bool j67 = (j == 5 || j == 6 || j == 12 || j == 13);
          const double exp_kp = (expected && j67) ? 96.0
                              : (expected && j5)  ? 112.0
                              : (j >= 14 ? 50.0 : HighlyDynamic::kWheelArmKp[j % 7]);
          const double exp_kd = (expected && j67) ? 8.2
                              : (expected && j5)  ? 7.5
                              : (j >= 14 ? 3.0  : HighlyDynamic::kWheelArmKd[j % 7]);
          assert(s.ruiwo_kp[j] == exp_kp && s.ruiwo_kd[j] == exp_kd);
          assert(s.vr_ruiwo_kp[j] == exp_kp && s.vr_ruiwo_kd[j] == exp_kd);
        }
      }
    }
  }
  // PA60 J3 PTM linear-zone anti-overflow guard & passive damping unit tests:
  {
    HighlyDynamic::Pa60J3Guard g;
    // 1) Standstill / gentle motion -> 100% bit-identical pass-through (zero static buzz).
    for (int k = 0; k < 200; ++k) {
      const auto o = g.update(0.10, 0.095, 0.15, 0.15, 1.5, 256.0, 0.002, 10.0);
      assert(o.q_cmd == 0.10 && o.v_cmd == 0.15 && std::abs(o.kd - 10.0) < 1e-9 && o.tau == 1.5);
    }
    // 2) Brisk circling velocity (2.2 rad/s, small error) -> Kd ramps smoothly to 14.5, PTM strictly <= 34.
    HighlyDynamic::Pa60J3Guard::Output o_fast{};
    for (int k = 0; k < 60; ++k) {
      o_fast = g.update(0.50, 0.49, 2.2, 2.1, 2.0, 256.0, 0.002, 10.0);
    }
    assert(o_fast.kd > 14.0 && o_fast.kd <= 14.5 + 1e-9);
    const double p_fast = 250.0 * (o_fast.q_cmd - 0.49) + o_fast.kd * (o_fast.v_cmd - 2.1) + o_fast.tau;
    assert(std::abs(p_fast) <= 34.0 + 1e-6);
    // 3) Severe PA60 overflow scenario (18-30-46 t=35.25s: e=+13 deg, ve=+2.5, tau=+16 -> raw P=+105):
    //    MUST project strictly inside PA60 linear peak-torque sweet spot (+34.0) with POSITIVE sign!
    HighlyDynamic::Pa60J3Guard::Output o_ovf{};
    for (int k = 0; k < 40; ++k) {
      o_ovf = g.update(-0.28, -0.28 - 13.0 * M_PI / 180.0, 2.04, -0.46, 15.5, 256.0, 0.002, 10.0);
    }
    const double p_ovf = 250.0 * (o_ovf.q_cmd - (-0.28 - 13.0 * M_PI / 180.0))
                       + o_ovf.kd * (o_ovf.v_cmd - (-0.46)) + o_ovf.tau;
    assert(p_ovf > 33.5 && p_ovf <= 34.0 + 1e-6);
    assert(std::abs(o_ovf.q_cmd - (-0.28 - 13.0 * M_PI / 180.0)) <= 0.14 + 1e-6);
    assert(std::abs(o_ovf.v_cmd - (-0.46)) <= 1.60 + 1e-6);
    assert(std::abs(o_ovf.tau) <= 6.0 + 1e-6);
    // 4) Negative extreme overflow mirror (e=-25 deg, ve=-4.0, tau=-18 -> raw P=-170):
    //    MUST project strictly to -34.0 with ZERO sign inversion!
    const auto o_neg = g.update(-0.50, -0.50 + 25.0 * M_PI / 180.0, -3.0, 1.0, -18.0, 256.0, 0.002, 10.0);
    const double p_neg = 250.0 * (o_neg.q_cmd - (-0.50 + 25.0 * M_PI / 180.0))
                       + o_neg.kd * (o_neg.v_cmd - 1.0) + o_neg.tau;
    assert(p_neg < -33.5 && p_neg >= -34.0 - 1e-6);
    // 5) NaN input safely resets to base_kd and 0 torque.
    const auto o_nan = g.update(NAN, 0.0, 0.0, 0.0, 0.0, 256.0, 0.002, 10.0);
    assert(o_nan.kd == 10.0 && o_nan.tau == 0.0);
  }
  // Raised-arm latched 1.75 Hz sagittal inverted-pendulum active damper unit tests:
  {
    HighlyDynamic::SagittalPendulumDamper d;
    const HighlyDynamic::SagittalPendulumDamper::Params kp{420.0, 4.5, 190.0, 2400.0};
    // 1) Folded posture AND deep folded-leg bowing (q_knee=+0.55 rad, q_leg=0) -> strictly 0.000 Nm!
    for (int k = 0; k < 100; ++k) {
      assert(std::abs(d.update(0.0, 0.0, 0.0, 0.5, 0.002, kp)) < 1e-12);
    }
    for (int k = 0; k < 100; ++k) {
      assert(std::abs(d.update(0.55, 0.0, 0.0, 0.5, 0.002, kp)) < 1e-12);
    }
    assert(!d.raised_armed);
    // 2) Raised folding-arm (q_leg=-0.35 rad, q_knee=+0.17 rad) with knee oscillating vs=+0.5, vc=0:
    //    MUST arm and oppose motion (negative torque) smoothly, bounded by +-190 Nm & slew <= 2400 Nm/s.
    double prev = 0.0;
    for (int k = 0; k < 250; ++k) {
      const double tau = d.update(0.17, -0.35, 0.0, 0.50, 0.002, kp);
      assert(std::abs(tau - prev) <= kp.slew_nm_per_sec * 0.002 + 1e-9);
      assert(tau >= -kp.max_tau_nm - 1e-9 && tau <= 1e-9);
      prev = tau;
    }
    assert(d.raised_armed);
    assert(prev < -180.0 && prev >= -190.0 - 1e-9);
    // 3) Transient q_leg->0 while knee still bent (q_knee=0.17 rad) mid-raised-bow MUST stay armed!
    for (int k = 0; k < 80; ++k) {
      prev = d.update(0.17, -0.002, 0.0, 0.50, 0.002, kp);
    }
    assert(d.raised_armed && prev < -180.0);
    // 4) Standstill while raised (vc=0, vs=0) -> decays cleanly to 0.0 Nm (zero static offset!).
    for (int k = 0; k < 500; ++k) {
      prev = d.update(0.17, -0.35, 0.0, 0.0, 0.002, kp);
    }
    assert(std::abs(prev) < 1e-3);
    // 5) Returning to folded upright (q_leg=0, q_knee=0.01) MUST disarm cleanly back to 0!
    for (int k = 0; k < 700; ++k) {
      prev = d.update(0.01, 0.0, 0.0, 0.50, 0.002, kp);
    }
    assert(!d.raised_armed && std::abs(prev) < 1e-3);
    // 6) Cold-start already raised (q_leg=-0.35 on tick 1) arms immediately without ramp lag.
    d.reset();
    const double tau_cold = d.update(0.17, -0.35, 0.0, 0.50, 0.002, kp);
    assert(d.raised_armed && tau_cold < -1.0);
    // 7) NaN input resets cleanly to 0.0.
    assert(d.update(NAN, -0.35, 0.0, 0.5, 0.002, kp) == 0.0);
    assert(!d.raised_armed);
  }
  // MotorevoArmPtmGuard: 12 non-J3 Ruiwo arm actuators (PA81 J1, PA72 J2/J4, PA43 J5/J6/J7)
  {
    for (int k = 0; k < 14; ++k) {
      if (k == 2 || k == 9) continue;
      const auto p = HighlyDynamic::MotorevoArmPtmGuard::paramsForArmOffset(k);
      HighlyDynamic::MotorevoArmPtmGuard g;
      const int j = k % 7;
      const double kp = (j == 0) ? 250.0 : (j == 1 ? 210.0 : (j == 3 ? 180.0 : (j == 4 ? 112.0 : 96.0)));
      const double base_kd = (j == 0) ? 15.0 : ((j == 1 || j == 3) ? 12.0 : 5.2);

      // (a) Bit-exact pass-through during fast voluntary tracking inside linear PTM envelope
      const double q_sens = 0.25, q_cmd = 0.285;
      const double v_sens = 2.80, v_cmd = 3.10;
      const double tau_ff = 2.50;
      const auto clean = g.update(q_cmd, q_sens, v_cmd, v_sens, tau_ff, kp, 0.002, base_kd, p);
      assert(clean.q_cmd == q_cmd && clean.v_cmd == v_cmd && clean.kd == base_kd && clean.tau == tau_ff);

      // (a2) Real-bag 1217ik hardware regressions:
      //      - PA72_10_36_KV50 (J2/J4): v_cmd=5.40 rad/s MUST be capped <= 4.30 rad/s (< 4.7 rad/s 48V saturation cliff!)
      //      - PA43_10_25_KV70 (J6/J7): 9 Hz wrist reversal (v_cmd=-2.29 vs v_sens=-0.53) MUST cap |v_send - v_sens| <= 0.95 rad/s!
      if (j == 1 || j == 3) {
        const auto pa72_fast = g.update(-0.80, -0.86, 5.40, 4.20, -5.5, 180.0, 0.002, 10.0, p);
        assert(std::abs(pa72_fast.v_cmd) <= 4.30 + 1.0e-9);
      }
      if (j == 5 || j == 6) {
        const auto pa43_rev = g.update(0.188, 0.199, -2.29, -0.53, -2.0, 96.0, 0.002, 8.2, p);
        assert(std::abs(pa43_rev.v_cmd - (-0.53)) <= 0.95 + 1.0e-9);
        assert(8.2 * std::abs(pa43_rev.v_cmd - (-0.53)) <= 7.85);
      }

      // (b) Extreme step jump + 11.5 rad/s velocity spike: PTM demand strictly capped <= max_safe_ptm
      //     and transmitted CAN velocity strictly capped <= 9.2 rad/s (< 10.0 rad/s 0x0E fault)
      const auto clamped = g.update(1.15, q_sens, 11.5, 4.0, 14.0, kp, 0.002, base_kd, p);
      const double p_actual = kp * (clamped.q_cmd - q_sens) + clamped.kd * (clamped.v_cmd - 4.0) + clamped.tau;
      assert(std::abs(p_actual) <= p.max_safe_ptm + 1.0e-5);
      assert(std::abs(clamped.v_cmd) <= p.max_v_can_rad_s + 1.0e-9);
      assert(std::abs(clamped.q_cmd - q_sens) <= p.max_safe_err_rad + 1.0e-9);

      // (c) Snag-release passive anti-whip damper: engages ONLY when v_sens overshoots v_cmd toward q_cmd,
      //     never during voluntary fast commands where |v_cmd| >= |v_sens|
      g.reset(base_kd);
      const auto vol = g.update(0.42, 0.30, 3.40, 3.10, 1.0, kp, 0.002, base_kd, p);
      assert(vol.kd == base_kd);
      const auto whip = g.update(0.42, 0.30, 0.20, 3.10, 1.0, kp, 0.002, base_kd, p);
      assert(whip.kd > base_kd);
    }
  }
  std::cout << "PASS: physical S62 left/right J3, full-arm Motorevo PTM guards, rigid wrist J6/J7 damping, full arm gains, mixed drivers, normal/VR selection, head/torso preservation, invalid layouts\n";
}
