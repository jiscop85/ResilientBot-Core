//! Messages between the three processes: one JSON object per line, see `protocol/PROTOCOL.md`.
//!
//! `SimReply::truth` is the only place where the true state exists. It has no counterpart in `ToControl`, so a
//! controller or detector cannot receive it by accident.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

pub const VERSION: u32 = 1;

/// Named groups of sensor values. `None` is a missing or rejected value.
pub type Channels = BTreeMap<String, Vec<Option<f64>>>;

#[derive(Debug, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ToSim<'a> {
    Configure { v: u32, model: &'a str, seed: u64, control_dt: f64, initial: &'a [f64] },
    Step { v: u32, seq: u64, u: &'a [f64], plant: &'a Plant },
    Shutdown { v: u32 },
}

/// Physical faults, applied inside the simulation. Neutral values mean a healthy plant.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Plant {
    /// Share of the commanded torque or force that arrives, per actuator.
    pub effectiveness: Vec<f64>,
    /// Share of the nominal torque or force limit that is left, per actuator.
    pub limit: Vec<f64>,
    /// Additional Coulomb friction per actuated joint, N m or N.
    pub friction: Vec<f64>,
    /// External torque or force per actuated joint, N m or N.
    pub external: Vec<f64>,
    /// Additional mass, kg, at the place that the model defines.
    pub payload: f64,
    /// External force on the body, N, in world axes.
    pub push: [f64; 3],
}

impl Plant {
    pub fn healthy(actuators: usize) -> Self {
        Plant {
            effectiveness: vec![1.0; actuators],
            limit: vec![1.0; actuators],
            friction: vec![0.0; actuators],
            external: vec![0.0; actuators],
            payload: 0.0,
            push: [0.0; 3],
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum FromSim {
    Ready { v: u32, actuators: usize, limits: Vec<f64> },
    Observation(SimReply),
    Error { v: u32, message: String },
}

#[derive(Debug, Clone, Deserialize)]
pub struct SimReply {
    pub v: u32,
    pub seq: u64,
    /// Simulation time, s.
    pub t: f64,
    pub channels: Channels,
    pub truth: Truth,
}

#[derive(Debug, Clone, Default, Deserialize, Serialize)]
pub struct Truth {
    /// The controlled quantities, in the units of the reference.
    pub y: Vec<f64>,
    /// Tilt of the pole or the trunk, rad. Zero for the joint.
    pub tilt: f64,
    /// True once the robot has fallen or left its permitted range.
    pub failed: bool,
    /// Torque or force that really acted.
    pub u: Vec<f64>,
    /// Full state for films and figures.
    pub state: Vec<f64>,
    /// Speed of the trunk or link when it hit something, m/s. Zero before that.
    pub impact: f64,
}

#[derive(Debug, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ToControl<'a> {
    Configure { v: u32, model: &'a str, controller: &'a str, control_dt: f64 },
    Observation { v: u32, seq: u64, t: f64, t_measured: Option<f64>, channels: &'a Channels, reference: &'a [f64], mode: &'a Mode },
    Shutdown { v: u32 },
}

/// What the supervisor allows the control engine to do.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Mode {
    pub state: String,
    /// Findings that the controller shall compensate, such as `sensor:q_link:0` or `dynamics`.
    pub accommodate: Vec<String>,
    /// Factor on the demanded motion, 0 to 1.
    pub scale: f64,
    pub stop: bool,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum FromControl {
    Ready {
        v: u32,
        #[serde(default)]
        info: serde_json::Value,
    },
    Command(Command),
    Error {
        v: u32,
        message: String,
    },
}

#[derive(Debug, Clone, Deserialize)]
pub struct Command {
    pub v: u32,
    pub seq: u64,
    pub u: Vec<f64>,
    pub health: Health,
}

#[derive(Debug, Clone, Default, Deserialize, Serialize)]
pub struct Health {
    /// Present abnormal findings. Empty when everything can be explained by the model.
    pub findings: Vec<String>,
    /// Alarm of each detector: threshold, residual, statistical.
    pub alarms: BTreeMap<String, bool>,
    /// Probability of each cause; they add up to one.
    pub causes: BTreeMap<String, f64>,
    /// False when the actuators cannot deliver what the task needs.
    pub capable: bool,
    /// The estimated error is inside the band of normal operation.
    pub on_target: bool,
    pub fall_predicted: bool,
    pub at_rest: bool,
    pub estimate: Vec<f64>,
    /// Signals for the learned detector and for figures.
    pub features: Vec<f64>,
}

impl Health {
    pub fn best_cause(&self) -> (&str, f64) {
        self.causes.iter().fold(("none", 0.0), |best, (k, &p)| if p > best.1 { (k.as_str(), p) } else { best })
    }
}

/// Turns values that cannot come from a working sensor into missing ones. Returns how many were removed.
pub fn sanitise(channels: &mut Channels, limit: f64) -> usize {
    let mut removed = 0;
    for value in channels.values_mut().flatten() {
        if value.is_some_and(|x| !x.is_finite() || x.abs() > limit) {
            *value = None;
            removed += 1;
        }
    }
    removed
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_controller_never_receives_the_truth() {
        let mode = Mode { state: "normal".into(), accommodate: vec![], scale: 1.0, stop: false };
        let channels = Channels::from([("q_link".to_string(), vec![Some(1.0), None])]);
        let line = serde_json::to_string(&ToControl::Observation {
            v: VERSION,
            seq: 1,
            t: 0.0,
            t_measured: Some(0.0),
            channels: &channels,
            reference: &[0.0],
            mode: &mode,
        })
        .unwrap();
        for word in ["truth", "fault", "effectiveness", "payload", "friction", "push", "external"] {
            assert!(!line.contains(word), "{word} in {line}");
        }
    }

    #[test]
    fn impossible_values_become_missing() {
        let mut c = Channels::from([("a".to_string(), vec![Some(f64::NAN), Some(1.0), Some(1e9), None])]);
        assert_eq!(sanitise(&mut c, 1e6), 2);
        assert_eq!(c["a"], vec![None, Some(1.0), None, None]);
    }
}
