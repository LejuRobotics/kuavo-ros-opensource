#pragma once

#include <Eigen/Core>
#include <qpOASES.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace ocs2 { namespace humanoid {
class WbcSolveError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// getPrimalSolution may return an auxiliary/homotopy solution after init failed.
template <class Matrix>
double validateQp(qpOASES::returnValue solve, qpOASES::returnValue read,
                  qpOASES::QProblemStatus status, const Matrix& A,
                  const Eigen::VectorXd& lower, const Eigen::VectorXd& upper,
                  const Eigen::VectorXd& solution, int iterations, double seconds) {
  double residual = std::numeric_limits<double>::infinity();
  if (solution.allFinite()) {
    const Eigen::VectorXd value = A * solution;
    if (value.allFinite())
      residual = std::max(0.0, std::max((lower - value).maxCoeff(),
                                      (value - upper).maxCoeff()));
  }
  if (solve != qpOASES::SUCCESSFUL_RETURN || read != qpOASES::SUCCESSFUL_RETURN ||
      status != qpOASES::QPS_SOLVED || !std::isfinite(residual) || residual > 1e-5) {
    std::ostringstream message;
    message << "[competition_wbc_fault] init=" << solve << " read=" << read
            << " status=" << status << " residual=" << residual
            << " iterations=" << iterations << " solve_ms=" << seconds * 1000;
    throw WbcSolveError(message.str());
  }
  return residual;
}
}}  // namespace ocs2::humanoid
