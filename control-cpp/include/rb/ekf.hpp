// Extended Kalman filter with one scalar measurement at a time. Jacobians come from central differences.
#pragma once

#include <Eigen/Dense>
#include <cmath>
#include <functional>

namespace rb {

template <int N>
class Ekf {
 public:
  using State = Eigen::Matrix<double, N, 1>;
  using Square = Eigen::Matrix<double, N, N>;
  using Dynamics = std::function<State(const State&, double input)>;  // time derivative

  State x = State::Zero();
  Square P = Square::Identity();

  static State advance(const Dynamics& f, const State& x, double u, double dt) {
    const State k1 = f(x, u);
    return x + dt * f(x + 0.5 * dt * k1, u);
  }

  static Square jacobian(const Dynamics& f, const State& x, double u, double dt) {
    Square F;
    for (int i = 0; i < N; ++i) {
      constexpr double h = 1e-5;
      const State e = State::Unit(i) * h;
      F.col(i) = (advance(f, x + e, u, dt) - advance(f, x - e, u, dt)) / (2 * h);
    }
    return F;
  }

  void predict(const Dynamics& f, double u, double dt, const State& noise_per_second) {
    const Square F = jacobian(f, x, u, dt);
    x = advance(f, x, u, dt);
    P = F * P * F.transpose();
    P.diagonal() += dt * noise_per_second;
  }

  double sigma(const State& h, double variance) const { return std::sqrt(h.dot(P * h) + variance); }

  void update(const State& h, double value, double variance) {
    const State g = P * h / (h.dot(P * h) + variance);
    x += g * (value - h.dot(x));
    const Square A = Square::Identity() - g * h.transpose();
    P = A * P * A.transpose() + variance * g * g.transpose();  // Joseph form stays symmetric and positive
  }
};

}  // namespace rb
