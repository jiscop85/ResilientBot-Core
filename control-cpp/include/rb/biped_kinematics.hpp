// Positions, joint axes and centre of mass of the biped, in world directions with the origin between the hips.
#pragma once

#include <Eigen/Dense>
#include <array>

#include "rb/biped_model.hpp"

namespace rb::biped {

constexpr std::array<double, 3> kMasses{kThighMass, kShankMass, kFootMass};

inline double mass() { return kTrunk + 2 * (kThighMass + kShankMass + kFootMass); }

struct Leg {
  std::array<Eigen::Vector3d, 5> axis, origin;  // hip roll, hip pitch, knee, ankle pitch, ankle roll
  std::array<Eigen::Vector3d, 3> centre;        // thigh, shank, foot
  Eigen::Vector3d sole;                         // centre of the sole
  // Whether joint j moves segment k.
  static bool moves(int segment, int joint) { return segment == 0 ? joint < 2 : segment == 1 ? joint < 3 : true; }
};

struct Pose {
  std::array<Leg, 2> legs;  // left, right
  Eigen::Vector3d trunk, com, support;  // support: middle between the soles
};

inline Eigen::Matrix3d skew(const Eigen::Vector3d& r) {
  Eigen::Matrix3d S;
  S << 0, -r.z(), r.y(), r.z(), 0, -r.x(), -r.y(), r.x(), 0;
  return S;
}

inline Pose forward(const Eigen::Matrix3d& trunk, const Eigen::VectorXd& q) {
  using Eigen::AngleAxisd;
  using Eigen::Vector3d;
  Pose p;
  p.trunk = trunk * Vector3d(0, 0, kTrunkCom);
  p.com = kTrunk * p.trunk;
  p.support.setZero();
  for (int s = 0; s < 2; ++s) {
    Leg& leg = p.legs[s];
    Eigen::Matrix3d R = trunk;
    Vector3d at = trunk * Vector3d(0, s == 0 ? kHip : -kHip, 0);
    const auto turn = [&](int j, const Vector3d& axis) {
      leg.axis[j] = R * axis;
      leg.origin[j] = at;
      R = R * AngleAxisd(q(5 * s + j), axis).matrix();
    };
    turn(0, Vector3d::UnitX());
    turn(1, Vector3d::UnitY());
    leg.centre[0] = at + R * Vector3d(0, 0, -kThigh / 2);
    at += R * Vector3d(0, 0, -kThigh);
    turn(2, Vector3d::UnitY());
    leg.centre[1] = at + R * Vector3d(0, 0, -kShank / 2);
    at += R * Vector3d(0, 0, -kShank);
    turn(3, Vector3d::UnitY());
    turn(4, Vector3d::UnitX());
    leg.centre[2] = at + R * Vector3d(kFootForward, 0, -kAnkle / 2);
    leg.sole = at + R * Vector3d(kFootForward, 0, -kAnkle);
    for (int k = 0; k < 3; ++k) p.com += kMasses[k] * leg.centre[k];
    p.support += 0.5 * leg.sole;
  }
  p.com /= mass();
  return p;
}

// Speed of the centre of mass over soles that stand still.
inline Eigen::Vector3d com_velocity(const Pose& p, const Eigen::Vector3d& spin, const Eigen::VectorXd& v) {
  using Eigen::Vector3d;
  Vector3d com = kTrunk * spin.cross(p.trunk), soles = Vector3d::Zero();
  for (int s = 0; s < 2; ++s) {
    const Leg& leg = p.legs[s];
    const auto speed = [&](const Vector3d& point, int segment) {
      Vector3d out = spin.cross(point);
      for (int j = 0; j < 5; ++j)
        if (Leg::moves(segment, j)) out += v(5 * s + j) * leg.axis[j].cross(point - leg.origin[j]);
      return out;
    };
    for (int k = 0; k < 3; ++k) com += kMasses[k] * speed(leg.centre[k], k);
    soles += 0.5 * speed(leg.sole, 2);
  }
  return com / mass() - soles;
}

}  // namespace rb::biped
