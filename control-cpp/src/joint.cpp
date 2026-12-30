// Smart joint: PID with feedforward, two encoders, current sensor, and a filter that also estimates a missing torque.
#include <algorithm>
#include <cmath>

#include "rb/ekf.hpp"
#include "rb/engine.hpp"
#include "rb/joint_model.hpp"

namespace rb {
namespace {

using namespace joint;
using Filter = Ekf<3>;  // angle, speed, torque that the model does not explain

class Joint final : public Controller {
 public:
  Joint(double dt, Handling handling)
      : dt_(dt),
        aware_(handles_faults(handling)),
        guarded_(checks_only(handling)),
        timed_(on_time(handling)),
        link_(dt),
        finder_({{"actuator", -1.0, 0.0}, {"friction", -4.0, 0.0}, {"external", -8.0, 8.0}, {"payload", 0.0, 3.0}}, 0.15, 0.05) {
    filter_.P.diagonal() << 1e-2, 1e-2, 1e-4;
  }

  Json info() const override {
    // Error dynamics of the linearised joint with PID: J e''' + (b + Kd) e'' + Kp e' + Ki e = 0.
    Eigen::Matrix3d A;
    A << 0, 1, 0, 0, 0, 1, -kI / kInertia, -kP / kInertia, -(kD + kDamping) / kInertia;
    const Eigen::Vector3cd e = A.eigenvalues();
    Json poles = Json::array();
    for (int i = 0; i < 3; ++i) poles.push_back({e(i).real(), e(i).imag()});
    return {{"gains", {kP, kI, kD}}, {"closed_loop_poles", poles}};
  }

  Output step(const Input& in) override {
    link_.look(in);
    const Reading qa = in.get("q_link"), qb = in.get("q_motor"), current = in.get("torque");
    if (in.t > 0)
      estimate(in, qa, qb, current);
    else
      start(in, qa, qb);
    Filter::State x = filter_.x;
    if (timed_)  // look ahead over the age of the newest message
      for (double s = time_; s < in.t - 0.5 * dt_; s += dt_) x = Filter::advance(dynamics_, x, history_.at(s), dt_);

    Output out;
    Health& h = out.health;
    diagnose(in, x, qa, qb, current, h);
    out.u = {in.mode.stop ? rest(x, h) : track(in, x)};
    judge(in, x, qa, qb, h);
    history_.add(in.t, std::clamp(out.u[0], -limit_, limit_));
    command_ = out.u[0];
    return out;
  }

 private:
  static constexpr double kP = 40, kI = 90, kD = 4;
  static constexpr double kVariance = 7e-4 * 7e-4;  // of an encoder with its offset, rad2
  static constexpr double kUnexplained = 0.55;      // torque above the spread of healthy joints, N m

  void start(const Input& in, Reading qa, Reading qb) {
    filter_.x << qa.value_or(qb.value_or(0)), 0, 0;
    time_ = in.t;
  }

  void estimate(const Input& in, Reading qa, Reading qb, Reading current) {
    const Filter::State noise(1e-9, 0.05, 6.0);
    const Filter::State h(1, 0, 0);
    // Without `timed_` every message is taken as new. Otherwise the filter works at the time of the measurement.
    const double until = timed_ ? in.measured.value_or(time_) : in.t;
    for (; time_ < until - 0.5 * dt_; time_ += dt_) {
      const bool newest = time_ > until - 1.5 * dt_;
      const double u = newest && in.measured && current ? *current : history_.at(time_);
      filter_.predict(dynamics_, u, dt_, noise);
    }
    if (!in.measured || (timed_ && *in.measured <= newest_)) {
      a_.skip(), b_.skip();
      return;
    }
    newest_ = *in.measured;
    const double sigma = filter_.sigma(h, kVariance);
    a_.look(qa, filter_.x(0), sigma);
    b_.look(qb, filter_.x(0), sigma);
    // Both encoders off to the same side: the link was moved. Only one of them off: that encoder is wrong.
    const bool same_way = (a_.outlier() || b_.outlier()) && a_.z() * b_.z() > 0 &&
                          std::min(std::abs(a_.z()), std::abs(b_.z())) > 2 && std::abs(a_.z() - b_.z()) < 1.5 * Watch::kGate;
    const bool alone = (a_.outlier() && (b_.failed() || !qb)) || (b_.outlier() && (a_.failed() || !qa));
    const bool common = same_way || alone;
    bool use_a = a_.use(common), use_b = b_.use(common), misled = false;
    if (a_.failed() && b_.failed() && a_.certain() != b_.certain()) {
      Watch& innocent = a_.certain() ? b_ : a_;
      innocent.reinstate();
      (a_.certain() ? use_b : use_a) = (a_.certain() ? qb : qa).has_value();
      misled = true;
    }
    if (aware_ && misled) filter_.P(0, 0) += 0.01, filter_.P(1, 1) += 1.0;
    if (aware_ && common) filter_.P(1, 1) += 0.5, filter_.P(2, 2) += 1.0;  // a blow: trust the sensors
    if (aware_ ? use_a : guarded_ ? a_.plausible(b_.good()) : qa.has_value()) filter_.update(h, *qa, kVariance);
    if (aware_ ? use_b : guarded_ ? b_.plausible(a_.good()) : qb.has_value()) filter_.update(h, *qb, kVariance);
  }

  void diagnose(const Input& in, const Filter::State& x, Reading qa, Reading qb, Reading current, Health& h) {
    if (a_.failed()) h.findings.push_back("sensor:q_link:0");
    if (b_.failed()) h.findings.push_back("sensor:q_motor:0");
    if (link_.failed()) h.findings.push_back("comm");

    // The current sensor shows when the drive gives less than was asked for.
    const double asked = std::clamp(command_, -kLimit, kLimit);
    const double missing = current && in.measured && link_.age() < 0.5 * dt_ ? std::abs(asked) - std::abs(*current) : 0;
    if (weak_drive_.add(missing > 0.25)) {
      h.findings.push_back("saturation");
      if (missing > 0.25) limit_ = std::max(0.2, limit_ + 0.1 * (std::abs(*current) - limit_));
    } else {
      limit_ = std::min(kLimit, limit_ + 0.5 * dt_);
    }

    load_ += 0.08 * (x(2) - load_);
    const bool strange = std::abs(load_) > kUnexplained;
    if (strange && !was_strange_) finder_.clear(), quiet_ = 0;
    quiet_ = strange ? 0 : quiet_ + dt_;
    was_strange_ = strange || (was_strange_ && quiet_ < 0.3);
    if (was_strange_) {
      const double u = current.value_or(command_);
      finder_.add(
          x(2), {u, sign(x(1)), 1.0, -(9.81 * kPayloadArm * std::sin(x(0)) + kPayloadArm * kPayloadArm * in.reference[2])}, dt_);
    }
    if (dynamics_found_.add(strange)) h.findings.push_back("dynamics");
    h.causes = causes_of(h.findings, finder_.probabilities());

    const double error = in.reference[0] - qa.value_or(x(0));
    h.threshold = std::abs(error) > 0.10 || (qa && qb && std::abs(*qa - *qb) > 0.03);
    const bool sum_a = cusum_a_.add(std::abs(a_.z())), sum_b = cusum_b_.add(std::abs(b_.z())),
               sum_d = cusum_d_.add(std::abs(x(2)) / 0.3);
    h.statistical = sum_a || sum_b || sum_d;
    h.features = {std::clamp(a_.z(), -20., 20.),
                  std::clamp(b_.z(), -20., 20.),
                  std::min(a_.energy(), 50.),
                  std::min(b_.energy(), 50.),
                  x(2),
                  command_,
                  x(1),
                  error,
                  missing,
                  link_.age(),
                  in.measured ? 0. : 1.,
                  qa && qb ? *qa - *qb : 0.,
                  qa && qb ? 0. : 1.};
    h.estimate = {x(0), x(1), x(2)};
  }

  double track(const Input& in, const Filter::State& x) {
    const double e = in.reference[0] - x(0), de = in.reference[1] - x(1);
    const bool compensate = aware_ && (in.mode.has("dynamics") || in.mode.has("saturation"));
    double u = kP * e + kD * de + kI * integral_ + kInertia * in.reference[2] + passive(in.reference[0], in.reference[1]);
    if (compensate) {
      u -= load_;  // the observer replaces the integral, which fades out
      integral_ *= 1 - 5 * dt_;
    } else if (std::abs(u) < kLimit) {  // no windup against the limit
      integral_ += e * dt_;
    }
    demand_ = u;
    return std::clamp(u, -kLimit, kLimit);
  }

  // Without torque the link would fall. It is led to its lowest point instead, where nothing has to hold it.
  double rest(const Filter::State& x, Health& h) {
    if (!resting_) resting_ = true, goal_ = x(0);
    goal_ -= std::clamp(goal_, -0.8 * dt_, 0.8 * dt_);
    h.at_rest = std::abs(x(0)) < 0.12 && std::abs(x(1)) < 0.05;
    demand_ = 0;
    return std::clamp(kP * (goal_ - x(0)) - kD * x(1) + passive(goal_, 0) - load_, -kLimit, kLimit);
  }

  void judge(const Input& in, const Filter::State& x, Reading, Reading, Health& h) {
    error_ += 0.02 * (std::abs(in.reference[0] - x(0)) - error_);
    h.on_target = error_ < 0.03;
    h.capable = !too_weak_.add(std::abs(demand_) > 1.02 * limit_ && error_ > 0.03);
  }

  double dt_;
  bool aware_, guarded_, timed_;
  Link link_;
  Filter filter_;
  Filter::Dynamics dynamics_ = [](const Filter::State& x, double u) -> Filter::State {
    return {x(1), (u - passive(x(0), x(1)) + x(2)) / kInertia, 0};
  };
  History history_;
  Watch a_, b_;
  CauseFinder finder_;
  Cusum cusum_a_{2.5, 20}, cusum_b_{2.5, 20}, cusum_d_{1.5, 40};
  Persistent weak_drive_{5}, dynamics_found_{8}, too_weak_{175};
  double time_ = 0, newest_ = -1, command_ = 0, integral_ = 0, load_ = 0, limit_ = kLimit, demand_ = 0, error_ = 0, quiet_ = 1,
         goal_ = 0;
  bool was_strange_ = false, resting_ = false;
};

}  // namespace

std::unique_ptr<Controller> make_joint(double dt, Handling handling) { return std::make_unique<Joint>(dt, handling); }

}  // namespace rb
