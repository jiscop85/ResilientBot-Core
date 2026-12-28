//! The recovery state machine: NORMAL, DEGRADED, RECOVERY and back, or a controlled stop.

use std::collections::BTreeMap;

use serde::Serialize;

use crate::protocol::{Health, Mode};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum State {
    Normal,
    /// Something is wrong; the cause is still being looked for.
    Degraded,
    /// Findings are being compensated.
    Recovery,
    /// Recovery is impossible: go to a safe rest under control.
    ControlledStop,
    Stopped,
    Failed,
}

impl State {
    pub fn name(self) -> &'static str {
        match self {
            State::Normal => "normal",
            State::Degraded => "degraded",
            State::Recovery => "recovery",
            State::ControlledStop => "controlled_stop",
            State::Stopped => "stopped",
            State::Failed => "failed",
        }
    }
}

/// Times in seconds of simulation.
#[derive(Debug, Clone, Serialize)]
pub struct Policy {
    /// An unexplained finding has to last this long before the state changes.
    pub confirm: f64,
    /// Act at once with this probability of the best cause ...
    pub confident: f64,
    /// ... or after this time, whatever the cause is.
    pub diagnose_at_most: f64,
    /// The error has to stay inside its band this long before NORMAL returns.
    pub settle: f64,
    /// A finding has to be gone this long before its compensation ends.
    pub release: f64,
    /// How fast the demanded motion shrinks when the actuators are too weak, 1/s, and the smallest factor.
    pub shrink: f64,
    pub smallest_scale: f64,
    /// Too weak even for the smallest motion for this long: stop.
    pub give_up: f64,
}

impl Default for Policy {
    fn default() -> Self {
        Policy { confirm: 0.004, confident: 0.7, diagnose_at_most: 0.06, settle: 0.4, release: 0.5, shrink: 0.5, smallest_scale: 0.3, give_up: 0.6 }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct Event {
    pub t: f64,
    pub kind: String,
    pub detail: String,
}

pub struct Supervisor {
    policy: Policy,
    dt: f64,
    enabled: bool,
    pub state: State,
    /// Findings under compensation, with the time for which each has been absent.
    accommodated: BTreeMap<String, f64>,
    scale: f64,
    pending_for: f64,
    in_state: f64,
    settled_for: f64,
    weak_for: f64,
    pub events: Vec<Event>,
}

impl Supervisor {
    pub fn new(policy: Policy, dt: f64, enabled: bool) -> Self {
        Supervisor {
            policy,
            dt,
            enabled,
            state: State::Normal,
            accommodated: BTreeMap::new(),
            scale: 1.0,
            pending_for: 0.0,
            in_state: 0.0,
            settled_for: 0.0,
            weak_for: 0.0,
            events: vec![],
        }
    }

    pub fn log(&mut self, t: f64, kind: &str, detail: impl Into<String>) {
        self.events.push(Event { t, kind: kind.into(), detail: detail.into() });
    }

    fn go(&mut self, t: f64, to: State, why: &str) {
        tracing::debug!(t, from = self.state.name(), to = to.name(), why, "state");
        self.log(t, "state", format!("{} -> {}: {why}", self.state.name(), to.name()));
        self.state = to;
        self.in_state = 0.0;
        self.settled_for = 0.0;
    }

    fn accept(&mut self, t: f64, findings: &[String]) {
        for f in findings {
            if self.accommodated.insert(f.clone(), 0.0).is_none() {
                self.log(t, "accommodate", f.clone());
            }
        }
    }

    pub fn step(&mut self, t: f64, health: &Health, robot_failed: bool) -> Mode {
        if self.enabled {
            self.advance(t, health, robot_failed);
        }
        self.mode()
    }

    fn advance(&mut self, t: f64, health: &Health, robot_failed: bool) {
        self.in_state += self.dt;
        if matches!(self.state, State::Stopped | State::Failed) {
            return;
        }
        if robot_failed {
            return self.go(t, State::Failed, "the robot has fallen or left its range");
        }
        if self.state == State::ControlledStop {
            if health.at_rest {
                self.go(t, State::Stopped, "at rest");
            }
            return;
        }
        if health.fall_predicted {
            return self.go(t, State::ControlledStop, "a fall cannot be avoided");
        }

        let pending: Vec<String> = health.findings.iter().filter(|f| !self.accommodated.contains_key(*f)).cloned().collect();
        self.pending_for = if pending.is_empty() { 0.0 } else { self.pending_for + self.dt };
        let mut released = vec![];
        for (finding, absent) in &mut self.accommodated {
            *absent = if health.findings.contains(finding) { 0.0 } else { *absent + self.dt };
            if *absent > self.policy.release {
                released.push(finding.clone());
            }
        }
        for finding in released {
            self.accommodated.remove(&finding);
            self.log(t, "release", finding);
        }

        self.weak_for = if health.capable { 0.0 } else { self.weak_for + self.dt };
        let step = self.policy.shrink * self.dt;
        // Demand less while the actuators are too weak, and more again as soon as they are not.
        if self.state == State::Recovery && !health.capable {
            self.scale = (self.scale - step).max(self.policy.smallest_scale);
        } else if health.capable {
            self.scale = (self.scale + step).min(1.0);
        }

        match self.state {
            State::Normal if self.pending_for >= self.policy.confirm => {
                self.log(t, "detected", pending.join(" "));
                self.go(t, State::Degraded, &pending.join(" "));
            }
            State::Degraded => {
                let (cause, p) = health.best_cause();
                if pending.is_empty() && self.in_state > self.policy.diagnose_at_most {
                    self.go(t, State::Normal, "the finding went away by itself");
                } else if !pending.is_empty() && (p >= self.policy.confident || self.in_state >= self.policy.diagnose_at_most) {
                    let label = if p >= self.policy.confident { cause } else { "uncertain" };
                    self.log(t, "diagnosed", format!("{label} {p:.2}"));
                    self.accept(t, &pending);
                    self.go(t, State::Recovery, label);
                }
            }
            State::Recovery => {
                self.accept(t, &pending);
                self.settled_for = if health.on_target && health.capable { self.settled_for + self.dt } else { 0.0 };
                if self.scale <= self.policy.smallest_scale && self.weak_for > self.policy.give_up {
                    self.go(t, State::ControlledStop, "the actuators are too weak for the task");
                } else if self.settled_for >= self.policy.settle {
                    self.go(t, State::Normal, "back on target");
                }
            }
            _ => {}
        }
    }

    pub fn mode(&self) -> Mode {
        Mode {
            state: self.state.name().into(),
            accommodate: self.accommodated.keys().cloned().collect(),
            scale: self.scale,
            stop: matches!(self.state, State::ControlledStop | State::Stopped | State::Failed) && self.enabled,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f64 = 0.002;

    fn healthy() -> Health {
        Health { capable: true, on_target: true, ..Health::default() }
    }

    fn ill(finding: &str, p: f64) -> Health {
        Health {
            findings: vec![finding.into()],
            causes: BTreeMap::from([("sensor".into(), p), ("actuator".into(), 1.0 - p)]),
            on_target: false,
            ..healthy()
        }
    }

    struct Bench(Supervisor, f64);

    impl Bench {
        fn new() -> Self {
            Bench(Supervisor::new(Policy::default(), DT, true), 0.0)
        }
        fn run(&mut self, seconds: f64, health: &Health) -> State {
            for _ in 0..(seconds / DT).round() as usize {
                self.1 += DT;
                self.0.step(self.1, health, false);
            }
            self.0.state
        }
    }

    #[test]
    fn a_clear_fault_goes_through_the_whole_cycle() {
        let mut b = Bench::new();
        assert_eq!(b.run(1.0, &healthy()), State::Normal);
        assert_eq!(b.run(0.004, &ill("sensor:q:0", 0.9)), State::Degraded);
        assert_eq!(b.run(0.004, &ill("sensor:q:0", 0.9)), State::Recovery);
        assert_eq!(b.0.mode().accommodate, vec!["sensor:q:0"]);
        let compensated = Health { on_target: true, ..ill("sensor:q:0", 0.9) };
        assert_eq!(b.run(0.5, &compensated), State::Normal);
        assert_eq!(b.0.mode().accommodate, vec!["sensor:q:0"], "the compensation stays while the fault is there");
        b.run(0.6, &healthy());
        assert!(b.0.mode().accommodate.is_empty());
    }

    #[test]
    fn an_uncertain_cause_is_called_uncertain_and_waits_for_the_deadline() {
        let mut b = Bench::new();
        b.run(0.03, &ill("dynamics", 0.5));
        assert_eq!(b.0.state, State::Degraded);
        b.run(0.05, &ill("dynamics", 0.5));
        assert_eq!(b.0.state, State::Recovery);
        assert!(b.0.events.iter().any(|e| e.kind == "diagnosed" && e.detail.starts_with("uncertain")));
    }

    #[test]
    fn weak_actuators_first_get_an_easier_task_and_then_a_stop() {
        let mut b = Bench::new();
        let weak = Health { capable: false, ..ill("dynamics", 0.1) };
        b.run(0.8, &weak);
        assert!(b.0.state == State::Recovery && b.0.mode().scale < 0.8);
        b.run(1.5, &weak);
        assert_eq!(b.0.state, State::ControlledStop);
        assert!(b.0.mode().stop);
        b.run(0.1, &Health { at_rest: true, ..weak });
        assert_eq!(b.0.state, State::Stopped);
        assert_eq!(b.run(5.0, &healthy()), State::Stopped, "only a person starts it again");
    }

    #[test]
    fn falls_and_disabled_supervision() {
        let mut b = Bench::new();
        b.0.step(0.0, &Health { fall_predicted: true, ..healthy() }, false);
        assert_eq!(b.0.state, State::ControlledStop);
        b.0.step(0.1, &healthy(), true);
        assert_eq!(b.0.state, State::Failed);
        let mut off = Supervisor::new(Policy::default(), DT, false);
        for _ in 0..1000 {
            assert_eq!(off.step(0.0, &ill("dynamics", 1.0), false), off.mode());
        }
        assert!(off.state == State::Normal && !off.mode().stop && off.mode().accommodate.is_empty());
    }
}
