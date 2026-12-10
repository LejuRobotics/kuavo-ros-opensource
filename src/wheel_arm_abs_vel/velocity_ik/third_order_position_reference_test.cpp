#include "third_order_position_reference.h"
#include "fixed_bandwidth_reference.h"
#include <cassert>
#include <fstream>
#include <iomanip>
#include <iostream>
using namespace velocity_ik;
int main(int argc,char**argv) {
  if(argc==3) {
    std::ifstream in(argv[1]);std::ofstream out(argv[2]);
    if(!in || !out)return 2;
    ContinuousVector r;double dt;Eigen::Vector3d target;
    out<<std::setprecision(17);
    while(in>>dt>>target.x()>>target.y()>>target.z()) {
      stepThirdOrderPosition(r,target,dt,5.);
      out<<r.p.transpose()<<' '<<r.v.transpose()<<' '<<r.a.transpose()<<'\n';
    }
    return in.eof()?0:3;
  }
  constexpr double dt=.002,pi=3.14159265358979323846;
  ContinuousVector r,old;r.reset(Eigen::Vector3d::Zero());old=r;
  double prev=0.,peak_a=0.,peak_delta=0.,old_peak_delta=0.;
  Eigen::Vector3d last_a=Eigen::Vector3d::Zero(),old_last=last_a;
  for(int k=0;k<1000;++k) {
    stepThirdOrderPosition(r,Eigen::Vector3d(.1,0,0),dt,5.);
    stepFixedVector(old,Eigen::Vector3d(.1,0,0),dt,5.);
    assert(r.p.x()>=prev-1e-13 && r.p.x()<=.1+1e-13);
    peak_a=std::max(peak_a,r.a.norm());
    peak_delta=std::max(peak_delta,(r.a-last_a).norm());
    old_peak_delta=std::max(old_peak_delta,(old.a-old_last).norm());
    prev=r.p.x();last_a=r.a;old_last=old.a;
  }
  assert((r.p-Eigen::Vector3d(.1,0,0)).norm()<1e-12);
  assert(r.v.norm()<1e-10 && r.a.norm()<1e-9);
  assert(peak_a<100. && peak_delta<.25*old_peak_delta);
  // Observation corrections cannot instantaneously change acceleration.
  r.p=Eigen::Vector3d(.1,-.2,.3);r.v=Eigen::Vector3d(.4,.1,-.2);
  r.a=Eigen::Vector3d(.3,-.2,.4);const auto before=r;
  stepThirdOrderPosition(r,before.p+Eigen::Vector3d(.1,0,0),1e-8,5.);
  assert((r.a-before.a).norm()<.001);
  assert((r.v-before.v).norm()<1e-7);
  // Exact ZOH stepping must be independent of tick subdivision.
  auto one=before,two=before;const Eigen::Vector3d target(-.3,.4,.7);
  stepThirdOrderPosition(one,target,.004,5.);
  stepThirdOrderPosition(two,target,.002,5.);stepThirdOrderPosition(two,target,.002,5.);
  assert((one.p-two.p).norm()<1e-12 && (one.v-two.v).norm()<1e-11 && (one.a-two.a).norm()<1e-9);
  // Filtering must preserve control geometry under rigid frame transforms.
  const Eigen::Matrix3d R=Eigen::AngleAxisd(.7,Eigen::Vector3d(1,2,3).normalized()).toRotationMatrix();
  const Eigen::Vector3d offset(.5,.2,-.1);auto a=before,b=before;
  b.p=R*a.p+offset;b.v=R*a.v;b.a=R*a.a;
  for(int k=0;k<200;++k){
    const Eigen::Vector3d u(.1*std::sin(k*.1),.2*std::cos(k*.07),.3);
    stepThirdOrderPosition(a,u,dt,5.);stepThirdOrderPosition(b,R*u+offset,dt,5.);
    assert((b.p-(R*a.p+offset)).norm()<1e-12);
    assert((b.v-R*a.v).norm()<1e-11 && (b.a-R*a.a).norm()<1e-9);
  }
  // Measure actual cutoff with 120Hz observations and 500Hz output.
  r.valid=false;double next=0.,input=0.,energy=0.;int count=0;
  for(int k=0;k<10000;++k){
    const double t=k*dt;
    if(t+1e-12>=next){input=.01*std::sin(2*pi*5.*t);next+=1./120.;}
    stepThirdOrderPosition(r,Eigen::Vector3d(input,0,0),dt,5.);
    if(k>=5000){energy+=r.p.x()*r.p.x();++count;}
  }
  const double gain=std::sqrt(2*energy/count)/.01;
  assert(std::abs(gain-std::sqrt(.5))<.015);
  r.reset(Eigen::Vector3d(.2,.3,.4));assert(r.v.isZero() && r.a.isZero());
  std::cout<<"PASS third-order position: no overshoot, stop, reset, continuous acceleration, ZOH subdivision, frame equivariance, 120Hz/500Hz cutoff gain="<<gain
           <<" step_peak_acceleration="<<peak_a<<" acceleration_change_ratio="<<peak_delta/old_peak_delta<<'\n';

  // --- Third-order SO(3) orientation shaper tests ---
  ContinuousRotation rot, rot2;
  const Eigen::Vector3d axis = Eigen::Vector3d(1., -2., 3.).normalized();
  const Eigen::Quaterniond goal(Eigen::AngleAxisd(0.6, axis));
  rot.reset(Eigen::Quaterniond::Identity());
  rot2.reset(Eigen::Quaterniond::Identity());
  double prev_ang = 0., rot_peak_delta = 0., rot2_peak_delta = 0.;
  Eigen::Vector3d last_ra = Eigen::Vector3d::Zero(), last_r2v = Eigen::Vector3d::Zero();
  for (int k = 0; k < 1000; ++k) {
    stepThirdOrderRotation(rot, goal, dt, 5.5);
    stepFixedRotation(rot2, goal, dt, 5.5);
    const double ang = Eigen::AngleAxisd(rot.q).angle();
    assert(ang >= prev_ang - 1e-12 && ang <= 0.6 + 1e-10);
    rot_peak_delta = std::max(rot_peak_delta, (rot.a - last_ra).norm());
    const Eigen::Vector3d r2a = (rot2.v - last_r2v) / dt;
    if (k == 0) rot2_peak_delta = std::max(rot2_peak_delta, r2a.norm());
    prev_ang = ang; last_ra = rot.a; last_r2v = rot2.v;
  }
  assert(fixedRotationError(goal, rot.q).norm() < 1e-9);
  assert(rot.v.norm() < 1e-8 && rot.a.norm() < 1e-7);
  assert(rot_peak_delta < 0.25 * rot2_peak_delta);
  // Quaternion double-cover invariance: target and -target must yield identical trajectory.
  ContinuousRotation rp, rn; rp.reset(Eigen::Quaterniond::Identity()); rn = rp;
  Eigen::Quaterniond neg_goal = goal; neg_goal.coeffs() *= -1.;
  for (int k = 0; k < 200; ++k) {
    stepThirdOrderRotation(rp, goal, dt, 5.5);
    stepThirdOrderRotation(rn, neg_goal, dt, 5.5);
    assert(fixedRotationError(rp.q, rn.q).norm() < 1e-12);
    assert((rp.v - rn.v).norm() < 1e-11 && (rp.a - rn.a).norm() < 1e-10);
  }
  // Continuous angular acceleration across sudden observation step.
  rot.q = Eigen::Quaterniond(Eigen::AngleAxisd(0.2, axis));
  rot.v = Eigen::Vector3d(0.3, -0.2, 0.4);
  rot.a = Eigen::Vector3d(-0.5, 0.3, 0.2);
  const auto rot_before = rot;
  stepThirdOrderRotation(rot, goal, 1e-8, 5.5);
  assert((rot.a - rot_before.a).norm() < 2e-3 && (rot.v - rot_before.v).norm() < 1e-7);
  // ZOH subdivision invariance.
  auto ro1 = rot_before, ro2 = rot_before;
  stepThirdOrderRotation(ro1, goal, .004, 5.5);
  stepThirdOrderRotation(ro2, goal, .002, 5.5);
  stepThirdOrderRotation(ro2, goal, .002, 5.5);
  assert(fixedRotationError(ro1.q, ro2.q).norm() < 1e-10);
  assert((ro1.v - ro2.v).norm() < 1e-9 && (ro1.a - ro2.a).norm() < 1e-8);
  // SO(3) spatial frame equivariance: rotating initial state & target by Q rotates output by Q.
  const Eigen::Quaterniond Q(R);
  auto ra = rot_before, rb = rot_before;
  rb.q = (Q * ra.q).normalized(); rb.v = R * ra.v; rb.a = R * ra.a;
  for (int k = 0; k < 200; ++k) {
    const Eigen::Quaterniond u(Eigen::AngleAxisd(0.25 * std::sin(k * .09), axis));
    stepThirdOrderRotation(ra, u, dt, 5.5);
    stepThirdOrderRotation(rb, (Q * u).normalized(), dt, 5.5);
    assert(fixedRotationError((Q * ra.q).normalized(), rb.q).norm() < 1e-11);
    assert((rb.v - R * ra.v).norm() < 1e-10 && (rb.a - R * ra.a).norm() < 1e-9);
  }
  // Exact -3 dB cutoff at 5.5 Hz with 120 Hz observations and 500 Hz output.
  rot.valid = false; next = 0.; input = 0.; energy = 0.; count = 0;
  for (int k = 0; k < 10000; ++k) {
    const double t = k * dt;
    if (t + 1e-12 >= next) { input = 0.02 * std::sin(2. * pi * 5.5 * t); next += 1. / 120.; }
    stepThirdOrderRotation(rot, Eigen::Quaterniond(Eigen::AngleAxisd(input, Eigen::Vector3d::UnitX())), dt, 5.5);
    if (k >= 5000) {
      const double y = fixedRotationError(rot.q, Eigen::Quaterniond::Identity()).x();
      energy += y * y; ++count;
    }
  }
  const double rot_gain = std::sqrt(2. * energy / count) / 0.02;
  assert(std::abs(rot_gain - std::sqrt(.5)) < 0.015);
  rot.reset(goal); assert(rot.v.isZero() && rot.a.isZero());
  // Defensive edge cases: non-positive dt/cutoff leave state unchanged; huge dt snaps O(1).
  {
    ContinuousVector vp; vp.reset(Eigen::Vector3d(0., 0., 0.));
    stepThirdOrderPosition(vp, Eigen::Vector3d(1., 2., 3.), 0., 5.5);
    stepThirdOrderPosition(vp, Eigen::Vector3d(1., 2., 3.), -0.002, 5.5);
    stepThirdOrderPosition(vp, Eigen::Vector3d(1., 2., 3.), 0.002, 0.);
    assert(vp.p.isZero() && vp.v.isZero() && vp.a.isZero());
    ContinuousRotation vr; vr.reset(Eigen::Quaterniond::Identity());
    stepThirdOrderRotation(vr, goal, 0., 5.5);
    stepThirdOrderRotation(vr, goal, -0.002, 5.5);
    stepThirdOrderRotation(vr, goal, 0.002, 0.);
    assert(fixedRotationError(vr.q, Eigen::Quaterniond::Identity()).norm() < 1e-12);
    stepThirdOrderRotation(vr, goal, 5.0, 5.5);
    assert(fixedRotationError(vr.q, goal).norm() < 1e-12 && vr.v.isZero() && vr.a.isZero());
  }
  std::cout<<"PASS third-order SO(3) rotation: no overshoot, double-cover, continuous accel, ZOH subdivision, SO(3) equivariance, defensive bounds, 120Hz/500Hz cutoff gain="<<rot_gain
           <<" accel_change_ratio="<<rot_peak_delta/rot2_peak_delta<<'\n';
}
