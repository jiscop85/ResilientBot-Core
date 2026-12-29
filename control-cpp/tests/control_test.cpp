#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "rb/biped_kinematics.hpp"
#include "rb/cartpole_model.hpp"
#include "rb/diagnosis.hpp"
#include "rb/ekf.hpp"
#include "rb/engine.hpp"
#include "rb/joint_model.hpp"
#include "rb/lqr.hpp"

using namespace rb;

TEST(Lqr, SolvesTheRiccatiEquationAndIsStable) {
  Eigen::MatrixXd A(2, 2), Q = Eigen::MatrixXd::Identity(2, 2);
  A << 1, 0.01, 0.2, 1;  // unstable
  const Eigen::VectorXd B = Eigen::Vector2d(0, 0.01);
  const Lqr r = solve_lqr(A, B, Q, 0.1);
  const Eigen::MatrixXd rest = A.transpose() * r.P * A - r.P - A.transpose() * r.P * B * r.K + Q;
  EXPECT_LT(rest.cwiseAbs().maxCoeff(), 1e-6 * r.P.cwiseAbs().maxCoeff());
  EXPECT_LT(r.poles.cwiseAbs().maxCoeff(), 1);
}

TEST(CartPole, EnergyIsKeptWithoutFrictionAndForce) {
  // Friction is part of the model, so its power is integrated as well.
  using namespace cartpole;
  Eigen::Vector4d x(0, 0.4, 0.3, -0.2);
  const auto energy = [](const Eigen::Vector4d& s) {
    const double J = kInertia + kPole * kArm * kArm;
    return 0.5 * (kCart + kPole) * s(2) * s(2) + kPole * kArm * std::cos(s(1)) * s(2) * s(3) + 0.5 * J * s(3) * s(3) +
           kPole * kGravity * kArm * std::cos(s(1));
  };
  const auto f = [](const Eigen::Vector4d& s) -> Eigen::Vector4d {
    const auto a = accelerations(s(1), s(2), s(3), 0);
    return {s(2), s(3), a(0), a(1)};
  };
  const double start = energy(x);
  double lost = 0;
  const double dt = 1e-4;
  for (int i = 0; i < 5000; ++i) {
    const Eigen::Vector4d mid = x + 0.5 * dt * f(x);
    lost += dt * (kDamping * mid(2) * mid(2) + kCoulomb * sign(mid(2)) * mid(2) + kPivot * mid(3) * mid(3));
    x += dt * f(mid);
  }
  EXPECT_NEAR(energy(x) + lost, start, 1e-5);
}

TEST(Ekf, IsConsistentOnALinearSystem) {
  std::mt19937 rng(4);
  std::normal_distribution<double> n;
  using F = Ekf<2>;
  const F::Dynamics f = [](const F::State& x, double u) -> F::State { return {x(1), u}; };
  F filter;
  filter.P = F::Square::Identity() * 0.01;
  F::State truth(0.05, -0.05);
  const F::State h(1, 0), noise(0, 1.0);
  const double dt = 0.01, r = 1e-4;
  double sum = 0;
  int count = 0;
  for (int i = 0; i < 6000; ++i) {
    const double u = std::sin(0.01 * i);
    truth = F::advance(f, truth, u, dt);
    truth(1) += std::sqrt(dt) * n(rng);
    filter.predict(f, u, dt, noise);
    filter.update(h, truth(0) + std::sqrt(r) * n(rng), r);
    if (i > 200) sum += (truth - filter.x).dot(filter.P.inverse() * (truth - filter.x)), ++count;
  }
  EXPECT_NEAR(sum / count, 2.0, 0.35);  // the mean of a chi-squared variable with two degrees of freedom
}

TEST(Watch, FindsAStepAndReturnsWhenItEnds) {
  std::mt19937 rng(1);
  std::normal_distribution<double> n(0, 1e-3);
  Watch w;
  const auto run = [&](int ticks, double offset) {
    int until = -1;
    for (int i = 0; i < ticks; ++i) {
      w.look(n(rng) + offset, 0, 1e-3);
      const bool use = w.use(false);
      EXPECT_FALSE(use && std::abs(w.z()) > Watch::kGate);
      if (w.failed() && until < 0) until = i;
    }
    return until;
  };
  EXPECT_EQ(run(20000, 0), -1) << "no false alarm";
  const int found = run(300, 0.02);
  EXPECT_GE(found, 0);
  EXPECT_LE(found, 10);
  run(400, 0);
  EXPECT_FALSE(w.failed());
}

TEST(Watch, TellsFrozenAndSilentSensorsAndIgnoresACommonBlow) {
  Watch frozen, silent, moved;
  for (int i = 0; i < 20; ++i) {
    frozen.look(0.5, 0.5, 1e-3), frozen.use(false);
    silent.look({}, 0.5, 1e-3), silent.use(false);
    moved.look(0.5 + 0.01 * i, 0, 1e-3);
    EXPECT_TRUE(moved.use(true));
  }
  EXPECT_TRUE(frozen.failed() && frozen.certain() && silent.failed() && silent.certain());
  EXPECT_FALSE(moved.failed());
}

TEST(Watch, SimpleGuardIgnoresFrozenAndWrongValuesButNotForever) {
  Watch alone, twin, frozen;
  int ignored = 0;
  for (int i = 0; i < 40; ++i) {
    alone.look(1.0 + 1e-3 * (i % 2), 0.0, 0.01), twin.look(1.0 + 1e-3 * (i % 2), 0.0, 0.01), frozen.look(0.5, 0.5, 0.01);
    ignored += !alone.plausible(false);
    EXPECT_FALSE(twin.plausible(true));  // its twin fits: this one is wrong
    EXPECT_EQ(frozen.plausible(false), i < 15);
  }
  EXPECT_EQ(ignored, 12);
}

TEST(Watch, MeasuresAConstantOffset) {
  std::mt19937 rng(2);
  std::normal_distribution<double> n(0, 1e-3);
  Watch w(true);
  for (int i = 0; i < 100; ++i) w.look(n(rng) + 0.2, 0, 1e-3), w.use(false);
  EXPECT_FALSE(w.failed());
  EXPECT_TRUE(w.faulty());
  EXPECT_NEAR(w.offset(), 0.2, 1e-3);
}

TEST(CauseFinder, NamesTheCauseAndAdmitsIgnorance) {
  std::mt19937 rng(3);
  std::normal_distribution<double> n(0, 0.1);
  const auto run = [&](auto residual, bool moving) {
    CauseFinder c({{"actuator", -1, 0}, {"friction", -4, 0}, {"external", -8, 8}}, 0.15, 0.05);
    for (int i = 0; i < 500; ++i) {
      const double t = 0.002 * i, u = moving ? 3 * std::sin(7 * t) : 3, v = moving ? std::cos(5 * t) : 0.5;
      c.add(residual(u, v, t) + n(rng), {u, std::tanh(v / 0.03), 1}, 0.002);
    }
    return c.probabilities();
  };
  EXPECT_GT(run([](double u, double, double) { return -0.4 * u; }, true)["actuator"], 0.95);
  EXPECT_GT(run([](double, double v, double) { return -1.5 * std::tanh(v / 0.03); }, true)["friction"], 0.95);
  EXPECT_GT(run([](double, double, double) { return 2.0; }, true)["external"], 0.95);
  EXPECT_GT(run([](double, double, double t) { return 4 * std::sin(60 * t); }, true)["unknown"], 0.95);
  // At constant torque and speed all causes leave the same residual.
  const auto still = run([](double, double, double) { return -1.2; }, false);
  for (const auto& [name, p] : still) EXPECT_LT(p, 0.5) << name;
}

TEST(Biped, KinematicsAndVelocityAgree) {
  Eigen::VectorXd q(10), v(10);
  q << 0.1, -0.3, 0.6, -0.2, -0.05, -0.1, -0.2, 0.4, -0.25, 0.08;
  v << 0.3, -0.2, 0.5, 0.1, -0.4, 0.2, 0.3, -0.6, 0.2, 0.1;
  const Eigen::Vector3d spin(0.3, -0.2, 0.1);
  const Eigen::Matrix3d R =
      (Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(-0.05, Eigen::Vector3d::UnitX())).matrix();
  const double h = 1e-6;
  const auto at = [&](double s) {
    const Eigen::Matrix3d turned = Eigen::AngleAxisd(s * spin.norm(), spin.normalized()).matrix() * R;
    const biped::Pose p = biped::forward(turned, q + s * v);
    return Eigen::Vector3d(p.com - p.support);
  };
  const Eigen::Vector3d numeric = (at(h) - at(-h)) / (2 * h);
  EXPECT_LT((numeric - biped::com_velocity(biped::forward(R, q), spin, v)).norm(), 1e-7);
  EXPECT_NEAR(biped::mass(), 27.0, 1e-9);
}

namespace {

std::string observation(double q, const std::string& mode = R"({"state":"normal","accommodate":[],"scale":1,"stop":false})",
                        double t = 0) {
  return R"({"v":1,"type":"observation","seq":0,"t":)" + std::to_string(t) + R"(,"t_measured":)" + std::to_string(t) +
         R"(,"channels":{"q_link":[)" + std::to_string(q) + R"(],"q_motor":[)" + std::to_string(q) +
         R"(],"torque":[0]},"reference":[0,0,0],"mode":)" + mode + "}";
}

const char* kConfigure = R"({"v":1,"type":"configure","model":"joint","controller":"fault_aware","control_dt":0.002})";

}  // namespace

TEST(Session, AnswersEveryKindOfBadMessageWithAnError) {
  Session s;
  const auto type = [&](const std::string& line) { return Json::parse(*s.answer(line)).at("type").get<std::string>(); };
  EXPECT_EQ(type(observation(0)), "error") << "not configured";
  for (const char* bad : {"", "{", "[]", R"({"v":2,"type":"configure"})", R"({"v":1,"type":"dance"})",
                          R"({"v":1,"type":"configure","model":"car","controller":"baseline","control_dt":0.002})",
                          R"({"v":1,"type":"configure","model":"joint","controller":"baseline","control_dt":0})"})
    EXPECT_EQ(type(bad), "error") << bad;
  EXPECT_EQ(type(kConfigure), "ready");
  EXPECT_EQ(type(observation(0.1)), "command");
  EXPECT_FALSE(s.answer(R"({"v":1,"type":"shutdown"})").has_value());
}

TEST(Session, StoppingAJointStillCarriesTheLink) {
  Session s;
  s.answer(kConfigure);
  // A link that is held out at 1.2 rad: letting go would drop it.
  const Json m =
      Json::parse(*s.answer(observation(1.2, R"({"state":"controlled_stop","accommodate":[],"scale":1,"stop":true})")));
  EXPECT_NEAR(m.at("u")[0].get<double>(), joint::kGravity * std::sin(1.2), 0.5);
}
