// Discrete linear quadratic regulator by iterating the Riccati equation until it stands still.
#pragma once

#include <Eigen/Dense>
#include <stdexcept>

namespace rb {

struct Lqr {
  Eigen::RowVectorXd K;  // u = -K x
  Eigen::MatrixXd P;
  Eigen::VectorXcd poles;  // of the closed loop, in the z-plane
};

inline Lqr solve_lqr(const Eigen::MatrixXd& A, const Eigen::VectorXd& B, const Eigen::MatrixXd& Q, double R) {
  Eigen::MatrixXd P = Q;
  for (int i = 0; i < 200000; ++i) {
    const Eigen::RowVectorXd K = (B.transpose() * P * A) / (R + B.dot(P * B));
    Eigen::MatrixXd next = Q + A.transpose() * P * (A - B * K);
    next = 0.5 * (next + next.transpose()).eval();
    const double change = (next - P).cwiseAbs().maxCoeff() / next.cwiseAbs().maxCoeff();
    P = next;
    if (change < 1e-12) {
      const Eigen::MatrixXd closed = A - B * K;
      return {K, P, closed.eigenvalues()};
    }
  }
  throw std::runtime_error("the Riccati equation did not converge");
}

}  // namespace rb
