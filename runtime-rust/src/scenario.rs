//! Scenario files, and the concrete trial that a seed makes out of a scenario.

use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::rng::Rng;

/// A fixed number, or a range from which the seed of the trial draws.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize, Serialize)]
#[serde(untagged)]
pub enum Amount {
    Fixed(f64),
    Range([f64; 2]),
}

impl Amount {
    fn draw(self, rng: &mut Rng) -> f64 {
        match self {
            Amount::Fixed(x) => x,
            Amount::Range([a, b]) => rng.between(a, b),
        }
    }

    fn valid(self) -> bool {
        match self {
            Amount::Fixed(x) => x.is_finite(),
            Amount::Range([a, b]) => a.is_finite() && b.is_finite() && a <= b,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Split {
    /// For design, tuning and training.
    Dev,
    /// Held out: only for the final evaluation.
    Test,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    SensorBias,
    SensorNoise,
    SensorDropout,
    SensorFreeze,
    CommDelay,
    CommLoss,
    Effectiveness,
    Friction,
    Saturation,
    ExternalTorque,
    Payload,
    Push,
    ControllerCrash,
}

/// A fault starts or ends at a time, or when a true signal passes a level.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Trigger {
    At(Amount),
    /// `|y[index]|` rises above the level.
    Above {
        index: usize,
        level: f64,
    },
    /// `|y[index]|` falls below the level.
    Below {
        index: usize,
        level: f64,
    },
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct FaultSpec {
    pub kind: Kind,
    /// Sensor group for sensor faults.
    #[serde(default)]
    pub channel: Option<String>,
    /// Sensor or actuator numbers, one of which is drawn.
    #[serde(default)]
    pub index: Vec<usize>,
    /// Severity in development trials. Units depend on the kind, see `docs/FAULT_MODELS.md`.
    pub severity: Amount,
    /// Severity in held-out trials; the same as in development when missing.
    #[serde(default)]
    pub severity_test: Option<Amount>,
    /// Give the severity a random sign.
    #[serde(default)]
    pub signed: bool,
    pub start: Trigger,
    /// Seconds after the start. Without `duration` and `stop` the fault stays.
    #[serde(default)]
    pub duration: Option<Amount>,
    #[serde(default)]
    pub stop: Option<Trigger>,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario {
    pub name: String,
    pub faults: Vec<FaultSpec>,
    /// Exists only in the held-out evaluation.
    #[serde(default)]
    pub held_out: bool,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Suite {
    pub model: String,
    pub control_dt: f64,
    pub duration: f64,
    pub scenarios: Vec<Scenario>,
}

/// A fault with every random choice made.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Fault {
    pub kind: Kind,
    pub channel: Option<String>,
    pub index: usize,
    pub severity: f64,
    pub start: Trigger,
    pub duration: Option<f64>,
    pub stop: Option<Trigger>,
    pub seed: u64,
}

impl Suite {
    pub fn load(path: &Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let suite: Suite = serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
        suite.check()?;
        Ok(suite)
    }

    fn check(&self) -> Result<(), String> {
        if !(self.control_dt > 0.0 && self.duration > self.control_dt && self.duration.is_finite()) {
            return Err("control_dt and duration must be positive".into());
        }
        for s in &self.scenarios {
            for f in &s.faults {
                let sensor = matches!(f.kind, Kind::SensorBias | Kind::SensorNoise | Kind::SensorDropout | Kind::SensorFreeze);
                if sensor != f.channel.is_some() {
                    return Err(format!("{}: `channel` belongs to sensor faults, and to all of them", s.name));
                }
                let share = matches!(f.kind, Kind::Effectiveness | Kind::Saturation | Kind::SensorDropout | Kind::CommLoss);
                for a in [Some(f.severity), f.severity_test].into_iter().flatten() {
                    let [lo, hi] = match a {
                        Amount::Fixed(x) => [x, x],
                        Amount::Range(r) => r,
                    };
                    if !a.valid() || (share && !(0.0..=1.0).contains(&lo)) || (share && hi > 1.0) {
                        return Err(format!("{}: severity {a:?} is not possible for {:?}", s.name, f.kind));
                    }
                }
            }
        }
        Ok(())
    }

    pub fn find(&self, name: &str) -> Option<&Scenario> {
        self.scenarios.iter().find(|s| s.name == name)
    }
}

impl Scenario {
    pub fn draw(&self, seed: u64, split: Split) -> Vec<Fault> {
        self.faults
            .iter()
            .enumerate()
            .map(|(i, f)| {
                let mut rng = Rng::stream(seed, &format!("{}/{i}", self.name));
                let index = if f.index.is_empty() { 0 } else { *rng.pick(&f.index) };
                let range = if split == Split::Test { f.severity_test.unwrap_or(f.severity) } else { f.severity };
                let mut severity = range.draw(&mut rng);
                if f.signed && rng.unit() < 0.5 {
                    severity = -severity;
                }
                let mut settle = |t: Trigger| match t {
                    Trigger::At(a) => Trigger::At(Amount::Fixed(a.draw(&mut rng))),
                    other => other,
                };
                let start = settle(f.start);
                let stop = f.stop.map(&mut settle);
                let duration = f.duration.map(|d| d.draw(&mut rng));
                Fault { kind: f.kind, channel: f.channel.clone(), index, severity, start, duration, stop, seed: rng.next_u64() }
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scenario() -> Scenario {
        serde_json::from_str(
            r#"{"name": "bias", "faults": [{"kind": "sensor_bias", "channel": "q_link", "index": [0, 1],
            "severity": [0.05, 0.2], "severity_test": [0.3, 0.4], "signed": true, "start": {"at": [2, 4]}}]}"#,
        )
        .unwrap()
    }

    #[test]
    fn a_seed_always_gives_the_same_trial() {
        let s = scenario();
        assert_eq!(s.draw(7, Split::Dev), s.draw(7, Split::Dev));
        assert_ne!(s.draw(7, Split::Dev), s.draw(8, Split::Dev));
    }

    #[test]
    fn severities_stay_in_the_range_of_their_split() {
        for seed in 0..200 {
            let dev = scenario().draw(seed, Split::Dev)[0].severity.abs();
            let test = scenario().draw(seed, Split::Test)[0].severity.abs();
            assert!((0.05..0.2).contains(&dev) && (0.3..0.4).contains(&test));
        }
    }

    #[test]
    fn impossible_scenarios_are_refused() {
        let suite = |fault: &str| {
            serde_json::from_str::<Suite>(&format!(
                r#"{{"model": "joint", "control_dt": 0.002, "duration": 1, "scenarios": [{{"name": "x", "faults": [{fault}]}}]}}"#
            ))
        };
        let ok = suite(r#"{"kind": "effectiveness", "severity": 0.5, "start": {"at": 1}}"#).unwrap();
        assert!(ok.check().is_ok());
        for bad in [
            r#"{"kind": "effectiveness", "severity": 1.5, "start": {"at": 1}}"#,
            r#"{"kind": "sensor_bias", "severity": 0.5, "start": {"at": 1}}"#,
            r#"{"kind": "payload", "severity": [2, 1], "start": {"at": 1}}"#,
        ] {
            assert!(suite(bad).unwrap().check().is_err(), "{bad}");
        }
        assert!(suite(r#"{"kind": "payload", "severity": 1, "start": {"at": 1}, "typo": 1}"#).is_err());
    }
}
