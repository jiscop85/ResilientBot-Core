// Inverted pendulum on a cart: LQR with integral action and a Kalman filter over position, angle and gyro.
#include <algorithm>
#include <array>
#include <cmath>

#include "rb/cartpole_model.hpp"
#include "rb/ekf.hpp"
#include "rb/engine.hpp"
#include "rb/lqr.hpp"

namespace rb {
namespace {

using namespace cartpole;
using Filter = Ekf<6>;  // position, angle, speed, angular speed, unexplained force on the cart, unexplained angular acceleration

class CartPole final : public Controller {
 public:
  CartPole(double dt, Handling handling)
      : dt_(dt),
        aware_(handles_faults(handling)),
        guarded_(checks_only(handling)),
        timed_(on_time(handling)),
        link_(dt),
        finder_({{"actuator", -1.0, 0.0}, {"friction", -10.0, 0.0}, {"external", -15.0, 15.0}}, 0.6, 0.05) {
    filter_.P.diagonal() << 1e-2, 1e-2, 1e-2, 1e-2, 1e-4, 1e-4;
    // Linear model about the upright pole without Coulomb friction, plus the integral of the position error.
    const Eigen::Vector2d per_angle = (accelerations(1e-6, 0, 0, 0) - accelerations(-1e-6, 0, 0, 0)) / 2e-6;
    const Eigen::Vector2d per_force = accelerations(0, 0, 0, 0.5) - accelerations(0, 0, 0, -0.5);
    const Eigen::Vector2d per_spin = accelerations(0, 0, 0.5, 0) - accelerations(0, 0, -0.5, 0);
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(5, 5);
    A(0, 2) = A(1, 3) = A(4, 0) = 1;
    A.block<2, 1>(2, 1) = per_angle;
    A.block<2, 1>(2, 2) = -kDamping * per_force;
    A.block<2, 1>(2, 3) = per_spin;
    Eigen::VectorXd B = Eigen::VectorXd::Zero(5);
    B.segment<2>(2) = per_force;
    const Eigen::MatrixXd I = Eigen::MatrixXd::Identity(5, 5);
    const Eigen::MatrixXd Ad = I + dt * A + 0.5 * dt * dt * A * A;
    const Eigen::VectorXd Bd = dt * (I + 0.5 * dt * A) * B;
    Eigen::VectorXd q(5);
    q << 60, 80, 2, 2, 40;
    lqr_ = solve_lqr(Ad, Bd, q.asDiagonal(), 0.05);
  }

  Json info() const override {
    Json gains = Json::array(), poles = Json::array();
    for (int i = 0; i < 5; ++i) gains.push_back(lqr_.K(i)), poles.push_back({lqr_.poles(i).real(), lqr_.poles(i).imag()});
    return {{"gains", gains}, {"closed_loop_poles_z", poles}, {"control_dt", dt_}};
  }

  Output step(const Input& in) override {
    link_.look(in);
    const std::array<Reading, 3> s{in.get("x"), in.get("theta"), in.get("gyro")};
    const Reading current = in.get("torque");
    if (in.t > 0) {
      estimate(in, s, current);
    } else {
      filter_.x << s[0].value_or(0), s[1].value_or(0), 0, s[2].value_or(0), 0, 0;
    }
    Filter::State x = filter_.x;
    if (timed_)
      for (double t = time_; t < in.t - 0.5 * dt_; t += dt_) x = Filter::advance(dynamics_, x, history_.at(t), dt_);

    Output out;
    Health& h = out.health;
    diagnose(in, x, s, current, h);
    out.u = {control(in, x, h)};
    history_.add(in.t, std::clamp(out.u[0], -limit_, limit_));
    command_ = out.u[0];
    return out;
  }

 private:
  static constexpr std::array<double, 3> kVariance{1e-6, 1.6e-6, 1.2e-4};
  static constexpr std::array<const char*, 3> kNames{"sensor:x:0", "sensor:theta:0", "sensor:gyro:0"};
  static constexpr double kUnexplained = 1.6;  // N

  static Filter::State direction(int i) { return Filter::State::Unit(i == 2 ? 3 : i); }

  void estimate(const Input& in, const std::array<Reading, 3>& s, Reading current) {
    Filter::State noise;
    // Without the angle sensor an unexplained force and a tilt look alike; the force then keeps its value.
    const double load_noise = aware_ && watch_[1].failed() ? 0.0 : 60.0;
    noise << 1e-9, 1e-9, 0.02, 0.05, load_noise, aware_ ? 300.0 : 0.0;
    const double until = timed_ ? in.measured.value_or(time_) : in.t;
    for (; time_ < until - 0.5 * dt_; time_ += dt_) {
      const bool newest = time_ > until - 1.5 * dt_;
      filter_.predict(dynamics_, newest && in.measured && current ? *current : history_.at(time_), dt_, noise);
    }
    if (!in.measured || (timed_ && *in.measured <= newest_)) {
      for (auto& w : watch_) w.skip();
      return;
    }
    newest_ = *in.measured;
    int off = 0, working = 0;
    for (int i = 0; i < 3; ++i) {
      const auto H = direction(i);
      watch_[i].look(s[i], H.dot(filter_.x), filter_.sigma(H, kVariance[i]));
      off += watch_[i].outlier();
      working += s[i].has_value() && !watch_[i].failed();
    }
    const bool common = off >= 2 || (off == 1 && working == 1);
    if (aware_ && common) filter_.P.diagonal() += (Filter::State() << 0, 0, 0.02, 0.1, 0.5, 5.0).finished();
    for (int i = 0; i < 3; ++i) {
      const bool use = watch_[i].use(common);
      if (aware_ ? use : guarded_ ? watch_[i].plausible(false) : s[i].has_value())
        filter_.update(direction(i), *s[i] - (aware_ ? watch_[i].offset() : 0), kVariance[i]);
    }
  }

  void diagnose(const Input& in, const Filter::State& x, const std::array<Reading, 3>& s, Reading current, Health& h) {
    for (int i = 0; i < 3; ++i)
      if (watch_[i].faulty()) h.findings.push_back(kNames[i]);
    if (link_.failed()) h.findings.push_back("comm");
    const double missing = current && in.measured && link_.age() < 0.5 * dt_ ? std::abs(command_) - std::abs(*current) : 0;
    if (weak_drive_.add(missing > 0.5)) {
      h.findings.push_back("saturation");
      if (missing > 0.5) limit_ = std::max(0.5, limit_ + 0.1 * (std::abs(*current) - limit_));
    } else {
      limit_ = std::min(kLimit, limit_ + dt_);
    }
    load_ += 0.05 * (x(4) - load_);
    const bool strange = std::abs(load_) > kUnexplained;
    if (strange && !was_strange_) finder_.clear();
    quiet_ = strange ? 0 : quiet_ + dt_;
    was_strange_ = strange || (was_strange_ && quiet_ < 0.3);
    if (was_strange_) finder_.add(x(4), {current.value_or(command_), sign(x(2)), 1.0}, dt_);
    blow_ += 0.15 * (x(5) - blow_);
    const bool hit = std::abs(blow_) > 3.0;
    if (dynamics_found_.add(strange || hit)) h.findings.push_back("dynamics");
    // Nothing on the cart accelerates the pole without its force: that can only come from outside.
    pushed_ = hit || (pushed_ && dynamics_found_.on());
    h.causes = causes_of(h.findings, pushed_ ? std::map<std::string, double>{{"external", 1.0}} : finder_.probabilities());

    const double error = in.reference[0] - s[0].value_or(x(0)), angle = s[1].value_or(x(1));
    h.threshold = std::abs(error) > 0.20 || std::abs(angle) > 0.15;
    h.statistical = false;
    for (int i = 0; i < 3; ++i) h.statistical |= cusum_[i].add(std::abs(watch_[i].z()));
    h.statistical |= cusum_[3].add(std::abs(x(4)) / 0.7);
    h.features = {std::clamp(watch_[0].z(), -20., 20.),
                  std::clamp(watch_[1].z(), -20., 20.),
                  std::clamp(watch_[2].z(), -20., 20.),
                  std::min(watch_[0].energy(), 50.),
                  std::min(watch_[1].energy(), 50.),
                  std::min(watch_[2].energy(), 50.),
                  x(4),
                  x(5),
                  command_,
                  x(2),
                  angle,
                  error,
                  missing,
                  link_.age(),
                  in.measured ? 0. : 1.,
                  s[0] && s[1] && s[2] ? 0. : 1.};
    h.estimate = {x(0), x(1), x(2), x(3), x(4)};
  }

  double control(const Input& in, const Filter::State& x, Health& h) {
    const double goal = in.mode.stop ? 0 : in.reference[0], speed = in.mode.stop ? 0 : in.reference[1];
    // An error far outside the linear range would ask for a tilt that cannot be caught again.
    const double off = std::clamp(x(0) - goal, -0.5, 0.5);
    Eigen::VectorXd e(5);
    // To accelerate the cart the pole has to lean, by acceleration / gravity for slow motions.
    const double acceleration = in.mode.stop ? 0 : in.reference[2];
    e << off, x(1) - acceleration / kGravity, x(2) - speed, x(3), integral_;
    double u = -lqr_.K.dot(e) + (kCart + kPole) * acceleration + kDamping * speed + kCoulomb * sign(speed);
    if (aware_ && (in.mode.has("dynamics") || in.mode.has("saturation"))) u -= std::clamp(load_, -8., 8.);
    if (std::abs(u) < kLimit) integral_ = std::clamp(integral_ + off * dt_, -0.3, 0.3);

    fallen_ = fallen_ || (std::abs(x(1)) > 0.75);
    if (aware_ && fallen_) u = -10 * x(2);  // the pole is lost: at least stop the cart before the end of the track
    error_ += 0.02 * (std::abs(x(0) - goal) + std::abs(x(1)) * 0.5 - error_);
    h.on_target = error_ < 0.08;
    h.capable = !too_weak_.add(std::abs(u) > 1.02 * limit_ && error_ > 0.08);
    h.fall_predicted = fallen_;
    h.at_rest = std::abs(x(2)) < 0.03 && std::abs(x(3)) < 0.08;
    return std::clamp(u, -kLimit, kLimit);
  }

  double dt_;
  bool aware_, guarded_, timed_;
  Link link_;
  Filter filter_;
  Filter::Dynamics dynamics_ = [](const Filter::State& x, double u) -> Filter::State {
    const Eigen::Vector2d a = accelerations(x(1), x(2), x(3), u + x(4));
    return (Filter::State() << x(2), x(3), a(0), a(1) + x(5), 0, -x(5) / 0.05).finished();
  };
  Lqr lqr_;
  History history_;
  std::array<Watch, 3> watch_{Watch(true), Watch(true), Watch(true)};
  CauseFinder finder_;
  std::array<Cusum, 4> cusum_{Cusum{2.5, 20}, Cusum{2.5, 20}, Cusum{2.5, 20}, Cusum{2.0, 40}};
  Persistent weak_drive_{5}, dynamics_found_{10}, too_weak_{100};
  double time_ = 0, newest_ = -1, command_ = 0, integral_ = 0, load_ = 0, blow_ = 0, limit_ = kLimit, error_ = 0, quiet_ = 1;
  bool was_strange_ = false, pushed_ = false, fallen_ = false;
};

}  // namespace

std::unique_ptr<Controller> make_cartpole(double dt, Handling handling) { return std::make_unique<CartPole>(dt, handling); }

}  // namespace rb
