#include "rb/engine.hpp"

#include <cmath>
#include <stdexcept>

namespace rb {

void Link::look(const Input& in) {
  age_ = in.measured ? in.t - *in.measured : age_ + dt_;
  const bool late = in.measured && age_ > 1.5 * dt_;
  lost_ = in.measured ? std::max(0.0, lost_ - 0.15) : std::min(lost_ + 1, 10.0);
  if (late || lost_ >= 3) {
    failed_ = true;
    good_ = 0;
  } else if (failed_) {
    good_ = in.measured ? good_ + 1 : 0;
    if (good_ > 100) failed_ = false;
  }
}

std::map<std::string, double> causes_of(const std::vector<std::string>& findings, const std::map<std::string, double>& split) {
  std::map<std::string, double> out;
  if (findings.empty()) return {{"none", 1.0}};
  std::map<std::string, double> kinds;
  for (const auto& f : findings) kinds[f.substr(0, f.find(':'))] = 1;
  for (const auto& [kind, one] : kinds) {
    if (kind == "dynamics") {
      for (const auto& [name, p] : split) out[name] += p;
    } else {
      out[kind] += one;
    }
  }
  double total = 0;
  for (const auto& [name, p] : out) total += p;
  for (auto& [name, p] : out) p /= total;
  return out;
}

namespace {

double finite(const Json& j) {
  const double x = j.get<double>();
  if (!std::isfinite(x)) throw std::runtime_error("a number is not finite");
  return x;
}

Input read(const Json& m) {
  Input in;
  in.t = finite(m.at("t"));
  if (!m.at("t_measured").is_null()) in.measured = finite(m.at("t_measured"));
  for (const auto& [name, values] : m.at("channels").items())
    for (const auto& v : values) in.channels[name].push_back(v.is_null() ? Reading{} : Reading{finite(v)});
  for (const auto& v : m.at("reference")) in.reference.push_back(finite(v));
  if (in.reference.size() != 3) throw std::runtime_error("the reference needs position, speed and acceleration");
  const Json& mode = m.at("mode");
  for (const auto& f : mode.at("accommodate")) in.mode.accommodate.insert(f.get<std::string>());
  in.mode.scale = finite(mode.at("scale"));
  in.mode.stop = mode.at("stop").get<bool>();
  return in;
}

}  // namespace

std::optional<std::string> Session::answer(const std::string& line) {
  Json out{{"v", kProtocol}};
  try {
    const Json m = Json::parse(line);
    if (m.at("v").get<int>() != kProtocol) throw std::runtime_error("wrong protocol version");
    const auto type = m.at("type").get<std::string>();
    if (type == "shutdown") return std::nullopt;
    if (type == "configure") {
      const auto model = m.at("model").get<std::string>(), kind = m.at("controller").get<std::string>();
      const double dt = finite(m.at("control_dt"));
      if (dt <= 0 || dt > 0.02) throw std::runtime_error("control_dt must be in (0, 0.02]");
      if (kind != "baseline" && kind != "guarded" && !(kind == "soft" && model == "biped") && kind != "timed" &&
          kind != "untimed" && kind != "fault_aware")
        throw std::runtime_error("no controller " + kind);
      const Handling handling = kind == "baseline"  ? Handling::none
                                : kind == "guarded" ? Handling::guarded
                                : kind == "soft"    ? Handling::soft
                                : kind == "timed"   ? Handling::timed
                                : kind == "untimed" ? Handling::untimed
                                                    : Handling::full;
      controller_ = model == "joint"      ? make_joint(dt, handling)
                    : model == "cartpole" ? make_cartpole(dt, handling)
                    : model == "biped"    ? make_biped(dt, handling)
                                          : throw std::runtime_error("no model " + model);
      out["type"] = "ready";
      out["info"] = controller_->info();
    } else if (type == "observation") {
      if (!controller_) throw std::runtime_error("configure first");
      const Output o = controller_->step(read(m));
      const Health& h = o.health;
      out["type"] = "command";
      out["seq"] = m.at("seq");
      out["u"] = o.u;
      out["health"] = {
          {"findings", h.findings},
          {"alarms", {{"threshold", h.threshold}, {"residual", !h.findings.empty()}, {"statistical", h.statistical}}},
          {"causes", h.causes},
          {"capable", h.capable},
          {"on_target", h.on_target},
          {"fall_predicted", h.fall_predicted},
          {"at_rest", h.at_rest},
          {"estimate", h.estimate},
          {"features", h.features}};
    } else {
      throw std::runtime_error("unknown message " + type);
    }
  } catch (const std::exception& e) {
    out = {{"v", kProtocol}, {"type", "error"}, {"message", e.what()}};
  }
  return out.dump();
}

}  // namespace rb
