#include "rb/diagnosis.hpp"

#include <algorithm>
#include <cmath>

namespace rb {

void Watch::look(Reading value, double prediction, double sigma) {
  present_ = value.has_value();
  if (!present_) {
    missing_ = std::min(missing_ + 1, 60.0);
    outlier_ = false;
    z_ = 0;
    return;
  }
  missing_ = std::max(0.0, missing_ - 0.3);
  same_ = *value == last_ ? same_ + 1 : 0;
  last_ = *value;
  sigma_ = sigma;
  if (failed_ && correct_) deviations_.push_back(*value - prediction);
  z_ = std::clamp((*value - offset_ - prediction) / sigma, -1e3, 1e3);
  outlier_ = std::abs(z_) > kGate;
}

bool Watch::use(bool common) {
  if (present_) {
    const double z2 = std::min(z_ * z_, 100.0);
    if (!common) energy_ += 0.03 * (z2 - energy_);
    if (outlier_ && !common) bad_ = std::min(bad_ + 1, 2 * kBad);
    if (!outlier_) bad_ = std::max(0.0, bad_ - 0.2);
  }
  const bool sick = bad_ >= kBad || energy_ > 6 || certain();
  if (sick) {
    failed_ = true;
    good_ = 0;
  } else if (failed_) {
    good_ = present_ && std::abs(z_) < 3 && energy_ < 3 ? good_ + 1 : 0;
    if (good_ > kHeal) failed_ = false;
  }
  if (!failed_ || certain()) deviations_.clear();
  constexpr size_t kEnough = 25;
  if (deviations_.size() == kEnough) {
    double mean = 0, spread = 0;
    for (double d : deviations_) mean += d / kEnough;
    for (double d : deviations_) spread += (d - mean) * (d - mean) / kEnough;
    deviations_.clear();
    if (std::sqrt(spread) < 2 * sigma_) {  // constant, so it is an offset; a small one is none
      failed_ = false, bad_ = 0, energy_ = 1;
      offset_ = std::abs(mean) > 3 * sigma_ ? mean : 0;
      return false;
    }
  }
  return present_ && !failed_ && (!outlier_ || common);
}

void CauseFinder::clear() {
  samples_.clear();
  time_ = 0;
  tick_ = 0;
}

void CauseFinder::add(double residual, const std::vector<double>& regressors, double dt) {
  time_ += dt;
  if (tick_++ % 5) return;  // neighbouring samples say the same
  samples_.push_back({residual, regressors});
  if (samples_.size() > 150) samples_.pop_front();
}

double CauseFinder::fit(size_t c, double* error) const {
  double xx = 1e-9, xy = 0;
  for (const auto& s : samples_) xx += s.x[c] * s.x[c], xy += s.x[c] * s.residual;
  const double p = std::clamp(xy / xx, causes_[c].lowest, causes_[c].highest);
  double sum = 0;
  for (const auto& s : samples_) sum += std::pow(s.residual - p * s.x[c], 2);
  *error = samples_.empty() ? 0 : sum / static_cast<double>(samples_.size());
  return p;
}

std::map<std::string, double> CauseFinder::probabilities() const {
  std::vector<double> score(causes_.size());
  const double independent = std::min(time_ / correlation_, 40.0);
  for (size_t c = 0; c < causes_.size(); ++c) {
    double error;
    fit(c, &error);
    score[c] = -0.5 * independent * std::log(error + sigma_ * sigma_);
  }
  // The last candidate: none of these causes. It wins when even the best one leaves much unexplained.
  score.push_back(-0.5 * independent * std::log(std::pow(kPoor * sigma_, 2)));
  const double best = *std::max_element(score.begin(), score.end());
  double total = 0;
  for (double& s : score) total += s = std::exp(s - best);
  std::map<std::string, double> out;
  for (size_t c = 0; c < causes_.size(); ++c) out[causes_[c].name] = score[c] / total;
  out["unknown"] = score.back() / total;
  return out;
}

double CauseFinder::parameter(const std::string& name) const {
  for (size_t c = 0; c < causes_.size(); ++c) {
    double error;
    if (causes_[c].name == name) return fit(c, &error);
  }
  return 0;
}

}  // namespace rb
