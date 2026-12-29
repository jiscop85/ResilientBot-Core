// Finding out which sensor or which part of the robot misbehaves.
#pragma once

#include <deque>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace rb {

using Reading = std::optional<double>;

// Watches one sensor. It is compared with a prediction that rests on the model and on all other sensors.
class Watch {
 public:
  static constexpr double kGate = 5;  // standard deviations

  // With `correct`, a constant offset is measured and subtracted, so that a sensor without a twin stays useful.
  explicit Watch(bool correct = false) : correct_(correct) {}

  // Looks at a new value. `sigma` is the expected standard deviation of value minus prediction.
  // `common` tells that other sensors deviate at the same moment: then the robot was moved, not the sensor damaged.
  void look(Reading value, double prediction, double sigma);
  bool outlier() const { return outlier_; }
  // Whether the value should enter the estimate; to be called once per tick after all sensors have been looked at.
  bool use(bool common);
  // A message without any value says nothing about a single sensor.
  void skip() { z_ = 0, outlier_ = false; }

  bool failed() const { return failed_; }
  // Not trusted as it is: failed, or in use with a corrected offset.
  bool faulty() const { return failed_ || offset_ != 0; }
  double offset() const { return offset_; }
  // Frozen or silent: proof that does not depend on the prediction.
  bool certain() const { return same_ >= kSame || missing_ >= kMissing; }
  // Another sensor turned out to have misled the prediction: start again.
  void reinstate() { failed_ = false, bad_ = 0, energy_ = 1, offset_ = 0; }
  bool good() const { return present_ && !outlier_ && same_ < kSame; }
  // The usual protection without a diagnosis: ignore values that stand still or are far off. Without a good twin
  // a value that stays far off is believed again after a while, because then the prediction may be the wrong one.
  bool plausible(bool twin) {
    waited_ = present_ && outlier_ && !twin ? waited_ + 1 : 0;
    return good() || (waited_ > kPatience && same_ < kSame);
  }
  double z() const { return z_; }
  double energy() const { return energy_; }

 private:
  static constexpr double kBad = 8, kMissing = 10;
  static constexpr int kSame = 15, kHeal = 150, kPatience = 12;
  bool present_ = false, outlier_ = false, failed_ = false;
  double z_ = 0, last_ = 0, energy_ = 1;
  double bad_ = 0, missing_ = 0;
  int same_ = 0, good_ = 0, waited_ = 0;
  bool correct_;
  double offset_ = 0, sigma_ = 1;
  std::vector<double> deviations_;
};

// One-sided cumulative sum: small deviations add up, chance does not.
class Cusum {
 public:
  Cusum(double slack, double level) : slack_(slack), level_(level) {}
  bool add(double magnitude) {
    sum_ = std::min(std::max(0.0, sum_ + magnitude - slack_), 2 * level_);
    return sum_ > level_;
  }

 private:
  double slack_, level_, sum_ = 0;
};

// Explains a residual by one cause at a time: residual = parameter * regressor. The probability of a cause compares
// how well each explains the samples since the residual appeared (Gaussian likelihood, equal priors).
class CauseFinder {
 public:
  struct Cause {
    std::string name;
    double lowest, highest;  // physically possible parameters
  };
  CauseFinder(std::vector<Cause> causes, double sigma, double correlation_time)
      : causes_(std::move(causes)), sigma_(sigma), correlation_(correlation_time) {}

  // `regressors` in the order of the causes.
  void add(double residual, const std::vector<double>& regressors, double dt);
  void clear();
  // A mean error of this many times sigma is no explanation any more.
  static constexpr double kPoor = 2.5;
  // Name to probability, with `unknown` for none of the causes. All causes are equally likely without samples.
  std::map<std::string, double> probabilities() const;
  double parameter(const std::string& name) const;
  double seconds() const { return time_; }

 private:
  struct Sample {
    double residual;
    std::vector<double> x;
  };
  double fit(size_t cause, double* error) const;
  std::vector<Cause> causes_;
  double sigma_, correlation_;
  std::deque<Sample> samples_;
  double time_ = 0;
  int tick_ = 0;
};

}  // namespace rb
