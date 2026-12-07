#include "forearm_roll_task.h"
#include "weighted_qp.h"
#include <cassert>
#include <limits>
#include <string>

using V = Eigen::Vector3d;
using velocity_ik::ForearmRollSettings;
using velocity_ik::forearmRollTask;

namespace {
// Bent-arm witness. J2 and J3 project onto the J5 roll axis. J6/J7 control
// the independent tilt axes; J4 and J1 carry active bend and reach requests.
Eigen::VectorXd solve(const velocity_ik::ForearmRollTask& task, double lo, double hi,
                      double bend=.3, double reach=.2, double allocation=0.,
                      double fixed_j2=std::numeric_limits<double>::quiet_NaN()) {
  Eigen::Matrix<double,3,7> J=Eigen::Matrix<double,3,7>::Zero();
  J.row(0)<<0.,-1.,.4,0.,1.,0.,0.;
  J(1,5)=J(2,6)=1.;
  const Eigen::MatrixXd A=task.sqrt_weight*J;
  Eigen::MatrixXd H=1.08*A.transpose()*A;
  H.diagonal().array()+=.0002; H(1,1)+=.08; H(2,2)+=.08;
  Eigen::VectorXd g=-1.08*A.transpose()*(task.sqrt_weight*task.velocity);
  H(0,0)+=2.; g(0)-=2.*reach; H(3,3)+=2.; g(3)-=2.*bend;
  Eigen::VectorXd lower=Eigen::VectorXd::Constant(7,-4.),upper=-lower,result;
  if (std::isfinite(fixed_j2)) { lower(1)=upper(1)=fixed_j2; lower(2)=upper(2)=0.; }
  const double weight=1.08*allocation*task.activation;
  H(4,4)+=weight;g(4)-=weight*task.feasible_joint_speed;
  lower(4)=lo;upper(4)=hi;int status=0;
  velocity_ik::WeightedQp qp;
  assert(qp.solve(H,g,lower,upper,Eigen::MatrixXd(0,7),Eigen::VectorXd(),Eigen::VectorXd(),&result,&status));
  return result;
}

void translationWithLevelHand() {
  ForearmRollSettings cfg; cfg.enabled=true; cfg.j5_allocation_weight=24.;
  cfg.max_shoulder_roll_assist_rad_s=.35;
  for (double sign : {-1.,1.}) {
    const V axis=sign*V::UnitX();
    const auto level=forearmRollTask(V::Zero(),axis,1.71,1.89,1.,1.,cfg,V::Zero(),1.8);
    assert(!level.saturated && level.activation==0. && level.velocity.isZero(0.));
    const auto q=solve(level,1.71,1.89,.3,.2,24.,1.8);
    assert(std::abs(q(4)-1.8)<.0005 && std::abs(q(4)-q(1))<.0005);
    const auto stop=forearmRollTask(-1.8*axis,axis,1.71,1.89,1.,1.,cfg,V::Zero(),1.8);
    assert(stop.saturated && std::abs(stop.feasible_joint_speed-1.71)<1e-12);
    assert(std::abs(axis.dot(stop.velocity)+.09)<1e-12);  // negative assist already spent
  }
}

void rotatingToolAndTranslatingArm() {
  ForearmRollSettings cfg;
  cfg.wrist_pivot_proximal_weight = 3.;
  cfg.roll_pivot_radius_extension_m = .1;
  cfg.roll_catchup_j2_weight = 2.;
  const V lever(.02, -.03, .17);
  for (double sign : {-1., 1.}) {
    const V axis = sign * V::UnitX(), omega = 4. * axis;
    const V tool_velocity = omega.cross(lever);
    auto turn = velocity_ik::proximalRollWeights(tool_velocity, omega, lever, axis, 4., cfg);
    assert(turn.pivot == 3. && turn.axial_pivot == 3. && turn.shoulder_catchup == 2.);
    auto slide = velocity_ik::proximalRollWeights(V::UnitY(), V::Zero(), lever, axis, 4., cfg);
    assert(slide.pivot == 0. && slide.axial_pivot == 0. && slide.shoulder_catchup == 0.);
    auto reach = velocity_ik::proximalRollWeights(tool_velocity + 2. * V::UnitY(), omega, lever, axis, .01, cfg);
    assert(reach.pivot == 0. && reach.axial_pivot == 0. && reach.shoulder_catchup == 0.);
    // Mirror the joint-coordinate convention as well as the Cartesian axis.
    cfg.enabled = true;
    const auto level = forearmRollTask(V::Zero(), axis, -1.89, -1.71, 1., 1., cfg, V::Zero(), -1.8);
    assert(!level.saturated && level.velocity.isZero());
  }
}

void fastRollDoesNotRatchet() {
  ForearmRollSettings cfg; cfg.enabled=true; cfg.max_shoulder_roll_assist_rad_s=.35;
  cfg.j5_allocation_weight=24.;
  for (double sign : {-1.,1.}) {
    Eigen::VectorXd dq=Eigen::VectorXd::Zero(7);
    for (int tick=0;tick<20;++tick) {
      const double other=-dq(1)+.4*dq(2), prior=dq(4);
      const V total=(other+prior)*V::UnitX();
      const double step=45.*.002;
      const auto task=forearmRollTask(sign*500.*std::acos(-1.)/180.*V::UnitX(),V::UnitX(),
          prior-step,prior+step,1.,1.,cfg,total,prior);
      assert(task.saturated && std::abs(task.feasible_joint_speed-(prior+sign*step))<1e-12);
      dq=solve(task,prior-step,prior+step,.3,.2,cfg.j5_allocation_weight);
      assert(sign*(-dq(1)+.4*dq(2))<=cfg.max_shoulder_roll_assist_rad_s+1e-6);
      assert(sign*(dq(4)-prior)>=step-1e-5);
    }
    const auto spent=forearmRollTask(8.*sign*V::UnitX(),V::UnitX(),-.09,.09,1.,1.,cfg,
        sign*.35*V::UnitX(),0.);
    assert(std::abs(spent.velocity.x()-sign*(.35+.09))<1e-12);
  }
}

void alternatelyPerturbedStationaryArm() {
  ForearmRollSettings cfg;cfg.enabled=true;cfg.excess_deadband_rad_s=.15;cfg.j5_allocation_weight=24.;
  for(int tick=0;tick<40;++tick) {
    const V vr=(tick%2?.15:-.15)*V::UnitX();
    auto task=forearmRollTask(vr,V::UnitX(),-.01,.01,1.,1.,cfg);
    assert(!task.saturated && task.activation==0. && task.velocity==vr);
    assert(solve(task,-.01,.01,.3,.2,24.)==solve({vr},-.01,.01));
  }
}
void elbowQuietGateReleasesMovingOrLaggingElbow() {
  ForearmRollSettings cfg;
  cfg.wrist_pivot_proximal_weight = 2.5;
  cfg.wrist_pivot_radius_m = 0.13;
  cfg.wrist_pivot_onset_rad_s = 0.90;
  cfg.roll_pivot_radius_extension_m = 0.09;
  cfg.roll_catchup_j2_weight = 6.0;
  cfg.roll_catchup_onset_rad_s = 1.35;
  const V lever(.02, -.03, .17), axis = V::UnitX(), omega = 4. * axis;
  const V tool_v = omega.cross(lever);

  const auto off = velocity_ik::proximalRollWeights(tool_v, omega, lever, axis, 4., cfg, V(0.8, 0., 0.), V(0.15, 0., 0.));
  assert(off.pivot == 2.5 && off.axial_pivot == 2.5 && off.shoulder_catchup == 6.0);

  cfg.elbow_quiet_speed_onset_m_s = 0.16;
  cfg.elbow_quiet_speed_full_m_s = 0.32;
  cfg.elbow_quiet_error_onset_m = 0.030;
  cfg.elbow_quiet_error_full_m = 0.065;
  const auto quiet = velocity_ik::proximalRollWeights(tool_v, omega, lever, axis, 4., cfg, V(0.10, 0., 0.), V(0.015, 0., 0.));
  assert(quiet.pivot == 2.5 && quiet.axial_pivot == 2.5 && quiet.shoulder_catchup == 6.0);
  const auto mid_v = velocity_ik::proximalRollWeights(tool_v, omega, lever, axis, 4., cfg, V(0.24, 0., 0.), V::Zero());
  assert(mid_v.pivot > 0. && mid_v.pivot < 2.5 && mid_v.shoulder_catchup > 0. && mid_v.shoulder_catchup < 6.0);
  const auto fast_e = velocity_ik::proximalRollWeights(tool_v, omega, lever, axis, 4., cfg, V(0.40, 0., 0.), V::Zero());
  assert(fast_e.pivot == 0. && fast_e.axial_pivot == 0. && fast_e.shoulder_catchup == 0.);
  const auto lag_e = velocity_ik::proximalRollWeights(tool_v, omega, lever, axis, 4., cfg, V::Zero(), V(0.08, 0., 0.));
  assert(lag_e.pivot == 0. && lag_e.axial_pivot == 0. && lag_e.shoulder_catchup == 0.);
}

}
int main(int argc, char** argv) {
  if (argc==2) {
    const std::string sample=argv[1];
    if (sample=="level") translationWithLevelHand();
    else if (sample=="ratchet") fastRollDoesNotRatchet();
    else if (sample=="stationary") alternatelyPerturbedStationaryArm();
    else return 2;
    return 0;
  }
  rotatingToolAndTranslatingArm();
  elbowQuietGateReleasesMovingOrLaggingElbow();
  ForearmRollSettings on; on.enabled=true;
  const V axis=V::UnitX(), fast(500.*std::acos(-1.)/180.,.7,-.4);
  const auto raw=forearmRollTask(fast,axis,-1.,1.,1.,1.,{});
  const auto clipped=forearmRollTask(fast,axis,-1.,1.,1.,1.,on);
  const auto a=solve(raw,-1.,1.),b=solve(clipped,-1.,1.);
  assert(clipped.saturated && clipped.velocity.x()==1.);
  assert(b.segment<2>(1).norm()<.02*a.segment<2>(1).norm());
  assert((a.tail<2>()-b.tail<2>()).norm()<1e-8);
  assert(b.tail<2>().isApprox(fast.tail<2>(),.001));
  for (V request : {V(.05,0.,0.),V(0.,.7,0.),V::Zero().eval()}) {
    auto task=forearmRollTask(request,axis,-.1,.1,1.,1.,on);
    assert(!task.saturated && task.velocity==request);
    assert(solve(task,-.1,.1)==solve({request},-.1,.1));
  }
  const auto mirror=forearmRollTask(-fast,-axis,-1.,1.,1.,1.,on);
  assert((mirror.velocity+clipped.velocity).norm()==0.);
  assert(forearmRollTask(fast,1e-8*axis,-1.,1.,1.,1.,on).velocity==fast);
  on.max_shoulder_roll_assist_rad_s=.35;
  double previous=2.;
  for (int angle=72;angle<=90;++angle) {
    const double t=(90.-angle)/18., fade=t*t*(3.-2.*t);
    auto task=forearmRollTask(fast,axis,-1.,fade,1.,fade,on);
    assert(task.velocity.x()<=previous+1e-12);
    assert(previous==2. || previous-task.velocity.x()<.12);
    auto q=solve(task,-1.,fade);
    assert(q.segment<2>(1).norm()<.36);
    V achieved(-q(1)+.4*q(2)+q(4),q(5),q(6));
    assert(achieved.dot(task.velocity)/task.velocity.squaredNorm()>.85);
    previous=task.velocity.x();
  }
  assert(std::abs(previous)<1e-12);
  auto braking=forearmRollTask(-fast,axis,.8,1.,1.,1.,on);
  assert(std::abs(braking.velocity.x()-.45)<1e-12);
}
