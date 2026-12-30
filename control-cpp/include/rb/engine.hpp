// What the robots have in common, and the message loop.
#pragma once

#include <deque>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "rb/diagnosis.hpp"

namespace rb {

using Json = nlohmann::json;
constexpr int kProtocol = 1;

struct Mode {
  std::set<std::string> accommodate;
  double scale = 1;
  bool stop = false;
  bool has(const std::string& finding) const { return accommodate.contains(finding); }
};

struct Input {
  double t = 0;
  std::optional<double> measured;  // time of the measurement; none when no message arrived
  std::map<std::string, std::vector<Reading>> channels;
  std::vector<double> reference;
  Mode mode;
  Reading get(const std::string& name, size_t i = 0) const { return channels.at(name).at(i); }
};

struct Health {
  std::vector<std::string> findings;
  bool threshold = false, statistical = false;  // the residual alarm is: there are findings
  std::map<std::string, double> causes;
  bool capable = true, on_target = true, fall_predicted = false, at_rest = false;
  std::vector<double> estimate, features;
};

struct Output {
  std::vector<double> u;
  Health health;
};

class Controller {
 public:
  virtual ~Controller() = default;
  virtual Output step(const Input& in) = 0;
  virtual Json info() const { return Json::object(); }
};

// All share gains and filter. `none` trusts every sensor, `guarded` ignores implausible values, `full` handles faults.
// Two more show what each part contributes: `timed` is guarded, but uses each message for the moment of its measurement;
// `untimed` is full without that. `soft` is guarded with low gains all the time and exists for the biped only.
enum class Handling { none, guarded, soft, timed, untimed, full };
inline bool checks_only(Handling h) { return h == Handling::guarded || h == Handling::soft || h == Handling::timed; }
inline bool handles_faults(Handling h) { return h == Handling::untimed || h == Handling::full; }
inline bool on_time(Handling h) { return h == Handling::timed || h == Handling::full; }
std::unique_ptr<Controller> make_joint(double dt, Handling handling);
std::unique_ptr<Controller> make_cartpole(double dt, Handling handling);
std::unique_ptr<Controller> make_biped(double dt, Handling handling);

// Tells late and lost messages from single sensors that are silent.
class Link {
 public:
  explicit Link(double dt) : dt_(dt) {}
  void look(const Input& in);
  bool failed() const { return failed_; }
  double age() const { return age_; }

 private:
  double dt_, age_ = 0, lost_ = 0;
  int good_ = 0;
  bool failed_ = false;
};

// Commands of the last second: the filter needs what acted while a message was on its way.
class History {
 public:
  void add(double t, double u) {
    items_.push_back({t, u});
    if (items_.size() > 1000) items_.pop_front();
  }
  double at(double t) const {
    for (auto it = items_.rbegin(); it != items_.rend(); ++it)
      if (it->first <= t + 1e-9) return it->second;
    return 0;
  }

 private:
  std::deque<std::pair<double, double>> items_;
};

// True when a condition has held for most of the last moments.
class Persistent {
 public:
  explicit Persistent(double ticks) : ticks_(ticks) {}
  bool add(bool condition) {
    level_ = condition ? std::min(level_ + 1, 1.5 * ticks_) : std::max(0.0, level_ - 1);
    if (level_ >= ticks_) on_ = true;
    if (level_ <= 0) on_ = false;
    return on_;
  }
  bool on() const { return on_; }

 private:
  double ticks_, level_ = 0;
  bool on_ = false;
};

// Each finding is one vote for its kind of cause; the votes of `dynamics` are split by `split`.
std::map<std::string, double> causes_of(const std::vector<std::string>& findings, const std::map<std::string, double>& split);

// Answers one line of the protocol. Returns nothing after a shutdown message.
class Session {
 public:
  std::optional<std::string> answer(const std::string& line);

 private:
  std::unique_ptr<Controller> controller_;
};

}  // namespace rb
