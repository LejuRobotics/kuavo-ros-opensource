// g++ -std=c++14 -I/usr/include/eigen3 -I.competition/devel/include
// -Isrc/humanoid-control/humanoid_wbc/include this.cpp -L.competition/devel/lib -lqpOASES
#include "humanoid_wbc/QpValidation.h"
#include <cassert>
#include <iostream>
using namespace qpOASES;
using namespace ocs2::humanoid;
int main() {
  Eigen::Matrix<double, 1, 2, Eigen::RowMajor> A;
  A << 1., 1.;
  Eigen::VectorXd lower(1), upper(1), solution(2);
  lower << 1.; upper << 1.; solution << .5, .5;
  assert(validateQp(SUCCESSFUL_RETURN, SUCCESSFUL_RETURN, QPS_SOLVED,
                    A, lower, upper, solution, 1, .001) == 0.);
  auto rejects = [&](returnValue solve, returnValue read, QProblemStatus status) {
    try { validateQp(solve, read, status, A, lower, upper, solution, 0, .002); }
    catch (const WbcSolveError&) { return true; }
    return false;
  };
  assert(rejects(RET_MAX_NWSR_REACHED, SUCCESSFUL_RETURN, QPS_HOMOTOPYQPSOLVED));
  assert(rejects(SUCCESSFUL_RETURN, RET_QP_NOT_SOLVED, QPS_SOLVED));
  solution << 1., 1.;
  assert(rejects(SUCCESSFUL_RETURN, SUCCESSFUL_RETURN, QPS_SOLVED));
  solution[0] = std::numeric_limits<double>::quiet_NaN();
  assert(rejects(SUCCESSFUL_RETURN, SUCCESSFUL_RETURN, QPS_SOLVED));

  // Force an unfinished active-set solve, then resume the identical QP.
  Eigen::Matrix<double, 3, 2, Eigen::RowMajor> constraints;
  constraints << 1.,1.,1.,0.,0.,1.;
  Eigen::VectorXd lo(3), hi(3);
  lo << 1.,0.,0.; hi << 1.,INFTY,INFTY;
  QProblem qp(2, 3);
  Options options; options.setToMPC(); options.printLevel = PL_NONE; qp.setOptions(options);
  real_t H[] = {1., 0., 0., 1.}, g[] = {-2., -4.};
  int n = 1;
  auto result = qp.init(H, g, constraints.data(), nullptr, nullptr, lo.data(), hi.data(), n);
  auto read = qp.getPrimalSolution(solution.data());
  std::cout << "init=" << result << " read=" << read << " status=" << qp.getStatus() << std::endl;
  assert(result == RET_MAX_NWSR_REACHED && qp.getStatus() == QPS_HOMOTOPYQPSOLVED);
  assert(rejects(result, read, qp.getStatus()));
  n = 200;
  real_t budget = .002;
  result = qp.hotstart(g, nullptr, nullptr, lo.data(), hi.data(), n, &budget);
  read = qp.getPrimalSolution(solution.data());
  assert(result == SUCCESSFUL_RETURN);
  assert(validateQp(result, read, qp.getStatus(), constraints, lo, hi, solution, n, budget) < 1e-5);
  // A subsequent incomplete solve is still rejected, even after valid history.
  g[0] = -5.;
  n = 0;
  result = qp.hotstart(g, nullptr, nullptr, lo.data(), hi.data(), n);
  read = qp.getPrimalSolution(solution.data());
  assert(rejects(result, read, qp.getStatus()));
  std::cout << "PASS partial QP rejected; bounded continuation validated" << std::endl;
}
