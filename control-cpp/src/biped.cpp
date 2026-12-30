// Standing biped: a balance controller that asks for forces at the feet, and a watch over every joint sensor and motor.
//
// The trunk pose follows from the leg angles because the soles stay on the ground. The controller computes the force and
// moment that bring the centre of mass (CoM) back, splits them over both feet inside their limits, and turns them into
// joint torques with the transposed Jacobians. See docs/THEORY.md.
#include <algorithm>
#include <array>
#include <cmath>

#include "rb/biped_kinematics.hpp"
#include "rb/ekf.hpp"
#include "rb/engine.hpp"

namespace rb {
namespace {

using namespace biped;
using Eigen::Matrix3d;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;

constexpr int kJoints = 10;
constexpr double kG = 9.81;

// Angle and speed of one joint from two encoders. The motion itself is unknown: white acceleration.
class JointFilter {
 public:
  void step(Reading a, Reading b, double dt, Handling handling) {
    const bool aware = handles_faults(handling), guarded = checks_only(handling);
    const auto still = [](const Ekf<2>::State& x, double) -> Ekf<2>::State { return {x(1), 0}; };
    filter_.predict(still, 0, dt, {1e-10, 30.0});
    const Ekf<2>::State h(1, 0);
    const double sigma = filter_.sigma(h, kVariance);
    a_.look(a, filter_.x(0), sigma);
    b_.look(b, filter_.x(0), sigma);
    const bool same_way =
        (a_.outlier() || b_.outlier()) && a_.z() * b_.z() > 0 && std::min(std::abs(a_.z()), std::abs(b_.z())) > 2;
    const bool alone = (a_.outlier() && (b_.failed() || !b)) || (b_.outlier() && (a_.failed() || !a));
    bool use_a = a_.use(same_way || alone), use_b = b_.use(same_way || alone);
    if (a_.failed() && b_.failed() && a_.certain() != b_.certain()) {
      (a_.certain() ? b_ : a_).reinstate();
      (a_.certain() ? use_b : use_a) = (a_.certain() ? b : a).has_value();
      if (aware) filter_.P(0, 0) += 0.01, filter_.P(1, 1) += 1;
    }
    if (aware && (same_way || alone)) filter_.P(1, 1) += 0.5;
    if (aware ? use_a : guarded ? a_.plausible(b_.good()) : a.has_value()) filter_.update(h, *a, kVariance);
    if (aware ? use_b : guarded ? b_.plausible(a_.good()) : b.has_value()) filter_.update(h, *b, kVariance);
  }
  void coast(double dt) {
    filter_.predict([](const Ekf<2>::State& x, double) -> Ekf<2>::State { return {x(1), 0}; }, 0, dt, {1e-10, 30.0});
    a_.skip(), b_.skip();
  }
  void start(double q) {
    filter_.x << q, 0;
    filter_.P.diagonal() << 1e-4, 1e-2;
  }
  double q() const { return filter_.x(0); }
  double v() const { return filter_.x(1); }
  const Watch& a() const { return a_; }
  const Watch& b() const { return b_; }

 private:
  static constexpr double kVariance = 1.2e-3 * 1.2e-3;
  Ekf<2> filter_;
  Watch a_, b_;
};

// Tilt about one axis from the inclinometer, the gyro and the legs of a robot that stands on flat soles.
class TiltFilter {
 public:
  void step(Reading tilt, Reading gyro, double legs, double dt, Handling handling) {
    const bool aware = handles_faults(handling), guarded = checks_only(handling);
    const auto still = [](const Ekf<2>::State& x, double) -> Ekf<2>::State { return {x(1), 0}; };
    filter_.predict(still, 0, dt, {1e-10, 20.0});
    const Ekf<2>::State ha(1, 0), hr(0, 1);
    tilt_.look(tilt, filter_.x(0), filter_.sigma(ha, kTilt));
    gyro_.look(gyro, filter_.x(1), filter_.sigma(hr, kGyro));
    const bool common = tilt_.outlier() && gyro_.outlier();
    const bool use_tilt = tilt_.use(common), use_gyro = gyro_.use(common);
    if (aware && common) filter_.P(1, 1) += 0.5;
    if (aware ? use_tilt : guarded ? tilt_.plausible(false) : tilt.has_value())
      filter_.update(ha, *tilt - (aware ? tilt_.offset() : 0), kTilt);
    if (aware ? use_gyro : guarded ? gyro_.plausible(false) : gyro.has_value())
      filter_.update(hr, *gyro - (aware ? gyro_.offset() : 0), kGyro);
    // The legs only take over when the inclinometer cannot be trusted; a lifted sole would mislead them.
    if (aware && tilt_.failed()) filter_.update(ha, legs, 4e-4);
  }
  void coast(double dt) {
    filter_.predict([](const Ekf<2>::State& x, double) -> Ekf<2>::State { return {x(1), 0}; }, 0, dt, {1e-10, 20.0});
    tilt_.skip(), gyro_.skip();
  }
  void start(double a) { filter_.x << a, 0; }
  double angle() const { return filter_.x(0); }
  double rate() const { return filter_.x(1); }
  const Watch& tilt() const { return tilt_; }
  const Watch& gyro() const { return gyro_; }

 private:
  static constexpr double kTilt = 5e-6, kGyro = 1.2e-4;
  Ekf<2> filter_;
  Watch tilt_{true}, gyro_{true};
};

// Compares the torque behind the gears with the command: a constant share is a weak motor, a constant value a limit.
class DriveWatch {
 public:
  void step(double command, Reading measured, double dt) {
    if (!measured) return;
    const double c = std::abs(command), m = *measured * (command < 0 ? -1 : 1), keep = 1 - dt / 0.10;
    cc_ = keep * cc_ + c * c, cm_ = keep * cm_ + c * m;
    if (cc_ * dt / 0.10 < 9) return found_.add(false), void();  // too little torque to judge
    share_ = std::clamp(cm_ / cc_, 0.02, 1.2);
    if (found_.add(share_ < (found_.on() ? 0.93 : 0.86))) {
      finder_.add(m, {c, 1.0}, dt);
      top_ = std::max(m, 0.995 * top_);
    } else {
      finder_.clear();
      top_ = 0;
    }
  }
  bool found() const { return found_.on(); }
  double share() const { return found() ? share_ : 1; }
  std::map<std::string, double> causes() const {
    auto p = finder_.probabilities();
    return {{"actuator", p["actuator"]}, {"saturation", p["saturation"]}, {"unknown", p["unknown"]}};
  }

 private:
  double cc_ = 0, cm_ = 0, share_ = 1, top_ = 0;
  Persistent found_{15};
  CauseFinder finder_{{{"actuator", 0.0, 1.0}, {"saturation", 0.0, 200.0}}, 0.6, 0.03};
};

class Biped final : public Controller {
 public:
  Biped(double dt, Handling handling)
      : dt_(dt), handling_(handling), aware_(handles_faults(handling)), timed_(on_time(handling)), link_(dt) {
    for (int i = 0; i < kJoints; ++i) stand_(i) = kStand[i % 5], limit_(i) = kLimit[i % 5];
    const Pose p = forward(Matrix3d::Identity(), stand_);
    home_ = p.com - p.support;
  }

  Json info() const override {
    // Linear pendulum with the balance law: c'' = -Kp c - Kd c' (integral left out).
    const double root = kStiffness - kDamper * kDamper / 4;
    return {{"mass", mass()},
            {"com_height", home_.z()},
            {"natural_frequency", std::sqrt(kG / home_.z())},
            {"com_poles", {{-kDamper / 2, std::sqrt(std::max(0.0, root))}, {-kDamper / 2, -std::sqrt(std::max(0.0, root))}}}};
  }

  Output step(const Input& in) override {
    link_.look(in);
    estimate(in);
    Output out;
    // Look ahead over the age of the newest message; without `timed_` it is taken as new.
    const double age = timed_ ? std::min(link_.age(), 0.1) : 0;
    for (int k = 0; k < 2; ++k) angle_[k] = tilt_[k].angle() + age * tilt_[k].rate();
    const Matrix3d R =
        (Eigen::AngleAxisd(angle_[1], Vector3d::UnitY()) * Eigen::AngleAxisd(angle_[0], Vector3d::UnitX())).matrix();
    VectorXd q(kJoints), v(kJoints);
    for (int i = 0; i < kJoints; ++i) q(i) = joints_[i].q(), v(i) = joints_[i].v();
    q += age * v;
    const Pose p = forward(R, q);
    const Vector3d spin(tilt_[0].rate(), tilt_[1].rate(), 0);
    const Vector3d com = p.com - p.support, drift = com_velocity(p, spin, v);
    diagnose(in, p, com, drift, out.health);
    const VectorXd u = fallen_ && aware_ ? soften(p, v) : balance(in, p, q, v, com, drift, spin, out.health);
    out.u.assign(u.data(), u.data() + kJoints);
    command_ = u;
    return out;
  }

 private:
  static constexpr double kStiffness = 45, kDamper = 12, kIntegral = 25;  // CoM, per kg
  static constexpr double kUpright = 700, kUprightDamper = 70;            // trunk, N m/rad and N m s/rad
  static constexpr double kPosture = 40, kPostureDamper = 2;              // joints, N m/rad and N m s/rad

  void estimate(const Input& in) {
    if (in.t == 0) {
      for (int i = 0; i < kJoints; ++i) joints_[i].start(in.get("q_link", i).value_or(stand_(i)));
      for (int k = 0; k < 2; ++k) tilt_[k].start(in.get("tilt", k).value_or(0));
      return;
    }
    if (!in.measured || (timed_ && *in.measured <= newest_)) {
      if (!timed_ || in.t - newest_ > 1.5 * dt_)
        for (auto& j : joints_) j.coast(timed_ ? 0 : dt_);
      return;
    }
    const double dt = timed_ && newest_ >= 0 ? *in.measured - newest_ : dt_;
    newest_ = *in.measured;
    for (int i = 0; i < kJoints; ++i) joints_[i].step(in.get("q_link", i), in.get("q_motor", i), dt, handling_);
    double legs[2] = {0, 0};
    for (int s = 0; s < 2; ++s) {
      legs[0] -= 0.5 * (joints_[5 * s].q() + joints_[5 * s + 4].q());
      legs[1] -= 0.5 * (joints_[5 * s + 1].q() + joints_[5 * s + 2].q() + joints_[5 * s + 3].q());
    }
    for (int k = 0; k < 2; ++k) tilt_[k].step(in.get("tilt", k), in.get("gyro", k), legs[k], dt, handling_);
    if (aware_ && link_.age() > 0.5 * dt_) return;  // command and torque would not belong together
    for (int i = 0; i < kJoints; ++i) drives_[i].step(command_(i), in.get("torque", i), dt_);
  }

  void diagnose(const Input& in, const Pose& p, const Vector3d& com, const Vector3d& drift, Health& h) {
    std::map<std::string, double> split;
    bool weak = false;
    for (int i = 0; i < kJoints; ++i) {
      if (joints_[i].a().faulty()) h.findings.push_back("sensor:q_link:" + std::to_string(i));
      if (joints_[i].b().faulty()) h.findings.push_back("sensor:q_motor:" + std::to_string(i));
      if (drives_[i].found()) {
        for (const auto& [name, prob] : drives_[i].causes()) split[name] += prob;
        weak = true;
      }
    }
    for (int k = 0; k < 2; ++k) {
      if (tilt_[k].tilt().faulty()) h.findings.push_back("sensor:tilt:" + std::to_string(k));
      if (tilt_[k].gyro().faulty()) h.findings.push_back("sensor:gyro:" + std::to_string(k));
    }
    if (link_.failed()) h.findings.push_back("comm");

    // Linear pendulum: acceleration = (g / height) (CoM - centre of pressure) + external force / mass.
    const double mg = mass() * kG, w2 = kG / std::max(0.3, com.z());
    for (int k = 0; k < 2; ++k) {
      const double pressure = pressure_(k);
      const double predicted = w2 * (com(k) - pressure) + force_(k) / mass();
      speed_(k) += dt_ * predicted;
      const double miss = drift(k) - speed_(k);
      speed_(k) += 0.10 * miss;
      force_(k) = std::clamp(force_(k) + mass() * 1.6 * miss, -0.5 * mg, 0.5 * mg);
    }
    const bool pushed = force_.norm() > 24;
    if (pushed_.add(pushed)) {
      // A push from outside or a load that the trunk carries: at one instant both look the same.
      split["external"] += 0.5, split["payload"] += 0.5;
    }
    if (weak || pushed_.on()) h.findings.push_back("dynamics");
    double total = 0;
    for (const auto& [name, prob] : split) total += prob;
    for (auto& [name, prob] : split) prob /= std::max(total, 1e-9);
    h.causes = causes_of(h.findings, split);

    double split_encoders = 0, energy = 1, z = 0, gap = 0;
    h.statistical = false;
    for (int i = 0; i < kJoints; ++i) {
      const Reading a = in.get("q_link", i), b = in.get("q_motor", i), m = in.get("torque", i);
      if (a && b) split_encoders = std::max(split_encoders, std::abs(*a - *b));
      if (m && link_.age() < 0.5 * dt_)
        gap = std::max(gap, std::abs(std::clamp(command_(i), -limit_(i), limit_(i)) - *m) / limit_(i));
      for (const Watch* w : {&joints_[i].a(), &joints_[i].b()})
        energy = std::max(energy, w->energy()), z = std::max(z, std::abs(w->z()));
      h.statistical |= sums_[i].add(std::max(std::abs(joints_[i].a().z()), std::abs(joints_[i].b().z())));
    }
    for (int k = 0; k < 2; ++k)
      h.statistical |= sums_[kJoints + k].add(std::max(std::abs(tilt_[k].tilt().z()), std::abs(tilt_[k].gyro().z())));
    h.statistical |= sums_[kJoints + 2].add(force_.norm() / 8);
    h.statistical |= sums_[kJoints + 3].add(gap / 0.02);
    const double lean = std::hypot(tilt_[0].angle(), tilt_[1].angle()), off = (com - home_).head<2>().norm();
    h.threshold = off > 0.05 || lean > 0.10 || split_encoders > 0.03;
    h.features = {std::min(z, 20.),
                  std::min(energy, 50.),
                  split_encoders,
                  gap,
                  force_(0),
                  force_(1),
                  off,
                  lean,
                  std::abs(tilt_[0].tilt().z()),
                  std::abs(tilt_[1].tilt().z()),
                  link_.age(),
                  in.measured ? 0. : 1.,
                  drift.head<2>().norm()};
    h.estimate = {com.x() - home_.x(), com.y() - home_.y(), com.z(), tilt_[0].angle(), tilt_[1].angle()};

    // Capture point: where a foot would have to stand to stop the motion.
    const Eigen::Vector2d capture = (com + drift / std::sqrt(w2)).head<2>();
    const double over = std::max(std::abs(capture.x()) - kFootLength, std::abs(capture.y()) - (kHip + kFootWidth));
    if (lost_.add((over > 0.10 && lean > 0.60) || lean > 0.72)) fallen_ = true;
    h.fall_predicted = fallen_;
    (void)p;
  }

  VectorXd balance(const Input& in, const Pose& p, const VectorXd& q, const VectorXd& v, const Vector3d& com,
                   const Vector3d& drift, const Vector3d& spin, Health& h) {
    Vector3d goal = home_;
    if (in.mode.stop) crouch_ = std::min(crouch_ + 0.10 * dt_, 0.12);  // sink slowly: a lower robot falls less far
    goal.z() -= crouch_;
    const bool compensate = aware_ && in.mode.has("dynamics");
    // Lean against a force, but only slowly: against a short push the lean would come when the push is over.
    const double w2 = kG / home_.z();
    for (int k = 0; k < 2; ++k)
      lean_(k) += dt_ / 1.0 * ((compensate ? std::clamp(-force_(k) / (mass() * w2), -0.03, 0.03) : 0.0) - lean_(k));
    // Late or missing messages cost phase margin. Softer gains give some of it back.
    const double soft = (aware_ && in.mode.has("comm")) || handling_ == Handling::soft ? 0.6 : 1.0;
    goal.head<2>() += lean_;
    const Vector3d e = goal - com;
    sum_ = (sum_ + dt_ * e.head<2>()).cwiseMax(-0.02).cwiseMin(0.02);
    const double m = mass();
    Vector3d force = m * (soft * kStiffness * e - soft * kDamper * drift);
    force.head<2>() += m * kIntegral * sum_;
    force.z() = m * (kG + soft * (150 * e.z() - 25 * drift.z()));
    const Vector3d moment =
        -soft * Vector3d(kUpright * angle_[0] + kUprightDamper * spin.x(), kUpright * angle_[1] + kUprightDamper * spin.y(), 0);

    // Weak legs should carry less.
    std::array<double, 2> burden{1, 1};
    if (compensate)
      for (int i = 0; i < kJoints; ++i) burden[i / 5] = std::max(burden[i / 5], std::min(3.0, 1 / drives_[i].share()));
    const auto wrench = distribute(p, com, force, moment, burden);
    VectorXd u(kJoints);
    pressure_.setZero();
    for (int s = 0; s < 2; ++s) {
      const Leg& leg = p.legs[s];
      const Vector3d f = wrench[s].head<3>(), n = wrench[s].tail<3>();
      for (int j = 0; j < 5; ++j) {
        const int i = 5 * s + j;
        Vector3d about = (leg.sole - leg.origin[j]).cross(f) + n;
        for (int k = 0; k < 3; ++k)
          if (leg.moves(k, j)) about += (leg.centre[k] - leg.origin[j]).cross(Vector3d(0, 0, -kMasses[k] * kG));
        const double posture = kPosture * (stand_(i) - q(i)) - kPostureDamper * v(i);
        u(i) = -leg.axis[j].dot(about) + (in.mode.stop ? 0.0 : posture);
      }
    }
    // The centre of pressure follows from the torques that really acted at the ankles.
    double fz = 0;
    for (int s = 0; s < 2; ++s) {
      const double carried = wrench[s](2);
      fz += carried;
      pressure_.x() += carried * (p.legs[s].sole - p.support).x() - wrench[s](4);
      pressure_.y() += carried * (p.legs[s].sole - p.support).y() + wrench[s](3);
    }
    pressure_ /= std::max(fz, 1.0);

    bool beyond = false;
    for (int i = 0; i < kJoints; ++i) {
      if (compensate && drives_[i].share() > 0.15) u(i) /= drives_[i].share();  // a dead motor cannot be made up for
      beyond |= std::abs(u(i)) > limit_(i);
      u(i) = std::clamp(u(i), -limit_(i), limit_(i));
    }
    const double off = (com - home_).head<2>().norm();
    error_ += 0.01 * (off - error_);
    h.on_target = error_ < 0.03 && std::hypot(tilt_[0].angle(), tilt_[1].angle()) < 0.06;
    h.capable = !too_weak_.add(beyond && error_ > 0.03);
    h.at_rest = in.mode.stop && crouch_ >= 0.12 && drift.norm() < 0.03;
    return u;
  }

  // Smallest foot forces (weighted) that give the wanted force and moment, then the limits of the soles.
  std::array<Eigen::Matrix<double, 6, 1>, 2> distribute(const Pose& p, const Vector3d& com, const Vector3d& force,
                                                        const Vector3d& moment, const std::array<double, 2>& burden) const {
    Eigen::Matrix<double, 6, 12> A = Eigen::Matrix<double, 6, 12>::Zero();
    Eigen::Matrix<double, 12, 1> inverse;
    for (int s = 0; s < 2; ++s) {
      const Vector3d r = p.legs[s].sole - p.support - com;
      A.block<3, 3>(0, 6 * s).setIdentity();
      A.block<3, 3>(3, 6 * s) = skew(r);
      A.block<3, 3>(3, 6 * s + 3).setIdentity();
      // Forces in N, moments in N m; moments are dear because the soles are small, about the vertical most of all.
      inverse.segment<6>(6 * s) << 1, 1, 1, 0.02, 0.05, 1e-4;
      inverse.segment<6>(6 * s) /= burden[s];
    }
    Eigen::Matrix<double, 6, 1> b;
    b << force, moment;
    const auto W = inverse.asDiagonal();
    const Eigen::Matrix<double, 6, 6> M = A * W * A.transpose() + 1e-9 * Eigen::Matrix<double, 6, 6>::Identity();
    const Eigen::Matrix<double, 12, 1> x = W * A.transpose() * M.ldlt().solve(b);
    std::array<Eigen::Matrix<double, 6, 1>, 2> out;
    for (int s = 0; s < 2; ++s) {
      out[s] = x.segment<6>(6 * s);
      const double fz = out[s](2) = std::max(0.0, out[s](2));
      out[s](0) = std::clamp(out[s](0), -0.5 * fz, 0.5 * fz);
      out[s](1) = std::clamp(out[s](1), -0.5 * fz, 0.5 * fz);
      out[s](3) = std::clamp(out[s](3), -0.9 * kFootWidth * fz, 0.9 * kFootWidth * fz);
      out[s](4) = std::clamp(out[s](4), -0.9 * kFootLength * fz, 0.9 * kFootLength * fz);
    }
    return out;
  }

  // The fall cannot be stopped any more: bend the legs against damping to take speed out of it.
  VectorXd soften(const Pose&, const VectorXd& v) const {
    VectorXd u(kJoints);
    for (int i = 0; i < kJoints; ++i) u(i) = std::clamp(-12.0 * v(i), -0.5 * limit_(i), 0.5 * limit_(i));
    return u;
  }

  double dt_;
  Handling handling_;
  bool aware_, timed_;
  Link link_;
  VectorXd stand_{kJoints}, limit_{kJoints}, command_ = VectorXd::Zero(kJoints);
  Vector3d home_;
  std::array<JointFilter, kJoints> joints_;
  std::array<TiltFilter, 2> tilt_;
  std::array<DriveWatch, kJoints> drives_;
  std::vector<Cusum> sums_ = std::vector<Cusum>(kJoints + 4, Cusum(3.0, 25));
  Persistent pushed_{20}, lost_{15}, too_weak_{150};
  Eigen::Vector2d force_ = Eigen::Vector2d::Zero(), speed_ = Eigen::Vector2d::Zero(), pressure_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d sum_ = Eigen::Vector2d::Zero(), lean_ = Eigen::Vector2d::Zero();
  std::array<double, 2> angle_{0, 0};
  double newest_ = -1, error_ = 0, crouch_ = 0;
  bool fallen_ = false;
};

}  // namespace

std::unique_ptr<Controller> make_biped(double dt, Handling handling) { return std::make_unique<Biped>(dt, handling); }

}  // namespace rb
