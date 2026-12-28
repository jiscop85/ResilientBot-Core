// Nominal data and equations of motion of the inverted pendulum on a cart.
#pragma once

#include <Eigen/Dense>
#include <cmath>

namespace rb::cartpole {
constexpr double kCart = 1.0, kPole = 0.30, kArm = 0.40, kInertia = 0.016;  // kg, kg, m to the centre of the pole, kg m2
constexpr double kDamping = 0.5, kCoulomb = 0.4, kPivot = 0.002;            // N s/m, N, N m s
constexpr double kGravity = 9.81, kLimit = 15;                              // m/s2, N

inline double sign(double v) { return std::tanh(v / 0.02); }

// Accelerations of cart and pole for a force on the cart. Angle zero is upright, positive towards positive x.
inline Eigen::Vector2d accelerations(double theta, double v, double w, double force) {
  Eigen::Matrix2d M;
  M << kCart + kPole, kPole * kArm * std::cos(theta), kPole * kArm * std::cos(theta), kInertia + kPole * kArm * kArm;
  const Eigen::Vector2d f(force - kDamping * v - kCoulomb * sign(v) + kPole * kArm * w * w * std::sin(theta),
                          kPole * kGravity * kArm * std::sin(theta) - kPivot * w);
  return M.inverse() * f;
}
}  // namespace rb::cartpole
