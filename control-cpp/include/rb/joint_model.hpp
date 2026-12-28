// Nominal data of the smart joint, as on its data sheet. The simulated joint differs from it a little.
#pragma once

#include <cmath>

namespace rb::joint {
constexpr double kInertia = 0.018 + 1.5 * 0.2 * 0.2 + 0.02;  // link about the axis and rotor, kg m2
constexpr double kGravity = 1.5 * 9.81 * 0.2;                // N m at a right angle
constexpr double kDamping = 0.05, kCoulomb = 0.15;           // N m s, N m
constexpr double kLimit = 8;                                 // N m
constexpr double kPayloadArm = 0.35;                         // m

inline double sign(double v) { return std::tanh(v / 0.03); }
inline double passive(double q, double v) { return kGravity * std::sin(q) + kDamping * v + kCoulomb * sign(v); }
}  // namespace rb::joint
