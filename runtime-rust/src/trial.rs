//! One experiment from start to end, tick by tick.

use std::f64::consts::TAU;
use std::path::Path;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use crate::child::{LinkError, Usage, Worker};
use crate::faults::Injector;
use crate::protocol::{sanitise, Command, FromControl, FromSim, Health, SimReply, ToControl, ToSim, VERSION};
use crate::rng::Rng;
use crate::scenario::{Fault, Kind, Scenario, Split, Suite};
use crate::supervisor::{Event, Policy, State, Supervisor};

/// Seconds of simulation without control after the control process had to be restarted.
const OUTAGE: f64 = 0.05;
const MOST_RESTARTS: usize = 3;
/// No sensor of these robots can report a larger number.
const IMPOSSIBLE: f64 = 1e4;

/// What counts as success. Fixed in `benchmarks/criteria.json` before the final evaluation.
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct Criterion {
    /// Largest RMS error over the last `window` seconds, in the unit of the reference.
    pub final_rms: f64,
    pub window: f64,
    /// Largest tilt in that window, rad.
    pub final_tilt: f64,
}

pub struct Rig {
    pub sim: Worker,
    pub control: Worker,
}

impl Rig {
    pub fn start(root: &Path) -> std::io::Result<Self> {
        let python = std::env::var("RB_PYTHON").unwrap_or_else(|_| "python3".into());
        let engine = std::env::var("RB_CONTROL").map_or_else(|_| root.join("build/control-cpp/rb_control"), Into::into);
        Ok(Rig {
            sim: Worker::start("simulation", &[python, "-m".into(), "resilientbot.server".into()])?,
            control: Worker::start("control engine", &[engine.display().to_string()])?,
        })
    }
}

#[derive(Debug, Clone)]
pub struct Trial<'a> {
    pub suite: &'a Suite,
    pub scenario: &'a Scenario,
    pub split: Split,
    pub seed: u64,
    /// `baseline`, `guarded`, `soft`, `timed`, `untimed` or `fault_aware`.
    pub controller: &'a str,
    /// Start state for stability studies; empty for the usual start.
    pub initial: Vec<f64>,
    /// Record every n-th tick; 0 for none.
    pub record: usize,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct Trace {
    pub t: Vec<f64>,
    pub reference: Vec<f64>,
    pub y: Vec<Vec<f64>>,
    pub tilt: Vec<f64>,
    pub state: Vec<&'static str>,
    pub fault: Vec<bool>,
    pub u: Vec<Vec<f64>>,
    pub truth: Vec<Vec<f64>>,
    pub alarms: Vec<[bool; 3]>,
    pub causes: Vec<std::collections::BTreeMap<String, f64>>,
    pub features: Vec<Vec<f64>>,
    pub scale: Vec<f64>,
}

#[derive(Debug, Clone, Serialize)]
pub struct Report {
    pub model: String,
    pub scenario: String,
    pub split: Split,
    pub seed: u64,
    pub controller: String,
    pub faults: Vec<Fault>,
    /// Start of the first fault, s.
    pub onset: Option<f64>,
    /// recovered, off_target, controlled_stop or failed.
    pub outcome: &'static str,
    pub success: bool,
    pub failed_at: Option<f64>,
    /// Errors against the full mission, from the onset (or from 1 s without a fault) to the end.
    pub rmse: f64,
    pub max_error: f64,
    pub final_rms: f64,
    /// From the onset until the error stays inside the band of the criterion for good.
    pub recovery_time: Option<f64>,
    /// First alarm after the onset per detector, s after the onset.
    pub delays: [Option<f64>; 3],
    /// Alarms that began while no fault had happened yet, per detector, and the time watched, s.
    pub false_alarms: [usize; 3],
    pub quiet_time: f64,
    /// Cause and probability when recovery began, and one second after the detection.
    pub diagnosis: Option<String>,
    pub cause: Option<(String, f64)>,
    /// Mean of the squared actuator use, each relative to its limit.
    pub effort: f64,
    /// Share of ticks with a command at its limit.
    pub saturated: f64,
    pub impact: f64,
    pub restarts: usize,
    pub rejected_values: usize,
    pub events: Vec<Event>,
    /// Host time, not simulation time.
    pub latency_us: Latency,
    #[serde(skip)]
    pub trace: Trace,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct Latency {
    /// Observation sent to the control engine until its command is back.
    pub control_median: f64,
    pub control_p99: f64,
    /// A whole tick: simulation, faults, control and supervision.
    pub tick_median: f64,
    pub tick_p99: f64,
}

/// The demanded motion, its speed and acceleration.
fn mission(model: &str, seed: u64) -> impl Fn(f64) -> [f64; 3] {
    let mut r = Rng::stream(seed, "mission");
    let waves: Vec<[f64; 3]> = match model {
        "joint" => {
            vec![[r.between(0.5, 0.9), r.between(0.7, 1.3), r.between(0.0, TAU)], [r.between(0.15, 0.35), r.between(2.0, 3.5), r.between(0.0, TAU)]]
        }
        "cartpole" => vec![[r.between(0.2, 0.35), r.between(0.7, 1.2), r.between(0.0, TAU)]],
        _ => vec![],
    };
    let fade = if model == "cartpole" { 2.0 } else { 1.0 };
    move |t| {
        // Every mission fades in, the pendulum more slowly than the joint.
        let s = (t / fade).clamp(0.0, 1.0);
        let (f, df, ddf) = (
            s.powi(3) * (10.0 - 15.0 * s + 6.0 * s * s),
            30.0 * s * s * (1.0 - s).powi(2) / fade,
            60.0 * s * (1.0 - s) * (1.0 - 2.0 * s) / (fade * fade),
        );
        let mut out = [0.0; 3];
        for [a, w, p] in &waves {
            let (y, dy, ddy) = (a * (w * t + p).sin(), a * w * (w * t + p).cos(), -a * w * w * (w * t + p).sin());
            out[0] += f * y;
            out[1] += df * y + f * dy;
            out[2] += ddf * y + 2.0 * df * dy + f * ddy;
        }
        out
    }
}

fn quantile(values: &mut [f64], q: f64) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    values.sort_by(f64::total_cmp);
    values[((values.len() - 1) as f64 * q).round() as usize]
}

fn version(v: u32, who: &str) -> Result<(), LinkError> {
    if v == VERSION {
        Ok(())
    } else {
        Err(LinkError::Malformed(format!("{who} speaks protocol {v}, not {VERSION}")))
    }
}

fn observation(reply: FromSim, seq: u64) -> Result<SimReply, LinkError> {
    match reply {
        FromSim::Observation(o) => {
            version(o.v, "simulation")?;
            if o.seq != seq {
                return Err(LinkError::Malformed(format!("observation {} instead of {seq}", o.seq)));
            }
            Ok(o)
        }
        FromSim::Error { message, .. } => Err(LinkError::Malformed(format!("simulation: {message}"))),
        FromSim::Ready { .. } => Err(LinkError::Malformed("unexpected ready".into())),
    }
}

fn configure_control(control: &mut Worker, trial: &Trial) -> Result<serde_json::Value, LinkError> {
    let dt = trial.suite.control_dt;
    match control.ask(&ToControl::Configure { v: VERSION, model: &trial.suite.model, controller: trial.controller, control_dt: dt })? {
        FromControl::Ready { v, info } => version(v, "control engine").map(|()| info),
        FromControl::Error { message, .. } => Err(LinkError::Malformed(message)),
        FromControl::Command(_) => Err(LinkError::Malformed("unexpected command".into())),
    }
}

/// Checks a command and holds it inside the limits. `None` when it cannot be used.
fn checked(reply: FromControl, seq: u64, limits: &[f64]) -> Option<Command> {
    let FromControl::Command(mut c) = reply else { return None };
    if c.v != VERSION || c.seq != seq || c.u.len() != limits.len() || c.u.iter().any(|x| !x.is_finite()) {
        return None;
    }
    for (u, limit) in c.u.iter_mut().zip(limits) {
        *u = u.clamp(-limit, *limit);
    }
    Some(c)
}

/// The linear analysis and gains that the control engine reports for a model.
pub fn describe(rig: &mut Rig, trial: &Trial) -> Result<serde_json::Value, LinkError> {
    configure_control(&mut rig.control, trial)
}

pub fn run(rig: &mut Rig, trial: &Trial, criterion: &Criterion) -> Result<Report, LinkError> {
    let (suite, dt) = (trial.suite, trial.suite.control_dt);
    let ready = rig.sim.ask(&ToSim::Configure { v: VERSION, model: &suite.model, seed: trial.seed, control_dt: dt, initial: &trial.initial })?;
    let (n, limits) = match ready {
        FromSim::Ready { v, actuators, limits } => {
            version(v, "simulation")?;
            (actuators, limits)
        }
        FromSim::Error { message, .. } => return Err(LinkError::Malformed(message)),
        FromSim::Observation(_) => return Err(LinkError::Malformed("unexpected observation".into())),
    };
    configure_control(&mut rig.control, trial)?;

    let faults = trial.scenario.draw(trial.seed, trial.split);
    if let Some(f) = faults.iter().find(|f| f.index >= n && !matches!(f.kind, Kind::Push) && f.channel.is_none()) {
        return Err(LinkError::Malformed(format!("actuator {} does not exist", f.index)));
    }
    let mut injector = Injector::new(&faults, n, dt);
    let mut supervisor = Supervisor::new(Policy::default(), dt, matches!(trial.controller, "fault_aware" | "untimed"));
    let wanted = mission(&suite.model, trial.seed);
    let mut u = vec![0.0; n];
    let mut health = Health { capable: true, ..Health::default() };
    let mut trace = Trace::default();
    let (mut onset, mut failed_at, mut blind_until, mut restarts, mut rejected) = (None, None, 0.0, 0, 0);
    let (mut errors, mut tilts) = (vec![], vec![]);
    let (mut delays, mut false_alarms, mut was) = ([None; 3], [0; 3], [false; 3]);
    let (mut effort, mut saturated, mut impact) = (0.0, 0usize, 0.0_f64);
    let (mut detected_at, mut cause) = (None, None);
    let (mut control_times, mut tick_times) = (vec![], vec![]);

    let ticks = (suite.duration / dt).round() as u64;
    for seq in 0..ticks {
        let begin = Instant::now();
        let plant = injector.plant();
        let o = observation(rig.sim.ask(&ToSim::Step { v: VERSION, seq, u: &u, plant: &plant })?, seq)?;
        let (t, truth) = (o.t, o.truth);
        for (kind, on) in injector.update(t, &truth.y) {
            let name = serde_json::to_value(kind).unwrap_or_default();
            supervisor.log(t, if on { "fault_on" } else { "fault_off" }, name.as_str().unwrap_or("fault"));
            if on {
                onset.get_or_insert(t);
            }
        }
        let (measured, mut channels) = injector.sense(t, o.channels);
        rejected += sanitise(&mut channels, IMPOSSIBLE);
        if injector.crash_requested() {
            rig.control.kill();
        }

        let full = wanted(t);
        let mode = supervisor.mode();
        let asked = Instant::now();
        if t >= blind_until {
            let reference = full.map(|x| x * mode.scale);
            let answer = rig.control.ask(&ToControl::Observation {
                v: VERSION,
                seq,
                t,
                t_measured: measured,
                channels: &channels,
                reference: &reference,
                mode: &mode,
            });
            match answer {
                Ok(reply) => match checked(reply, seq, &limits) {
                    Some(c) => {
                        u = c.u;
                        health = c.health;
                    }
                    None => supervisor.log(t, "bad_command", "held the last command"),
                },
                Err(e) if restarts < MOST_RESTARTS => {
                    tracing::warn!(t, %e, "restarting the control engine");
                    supervisor.log(t, "process_restart", e.to_string());
                    rig.control.restart().map_err(|e| LinkError::Disconnected(e.to_string()))?;
                    configure_control(&mut rig.control, trial)?;
                    restarts += 1;
                    blind_until = t + OUTAGE;
                }
                Err(e) => return Err(e),
            }
        }
        control_times.push(asked.elapsed().as_secs_f64() * 1e6);
        supervisor.step(t, &health, truth.failed);
        if supervisor.state != State::Normal && onset.is_some() {
            detected_at.get_or_insert(t);
        }
        if detected_at.is_some_and(|at| t <= at + 1.0) && !health.findings.is_empty() {
            let (name, p) = health.best_cause();
            cause = Some((name.to_string(), p));
        }

        let error = if suite.model == "biped" { truth.y.iter().map(|y| y * y).sum::<f64>().sqrt() } else { (truth.y[0] - full[0]).abs() };
        errors.push(error);
        tilts.push(truth.tilt.abs());
        impact = impact.max(truth.impact);
        if truth.failed {
            failed_at.get_or_insert(t);
        }
        effort += u.iter().zip(&limits).map(|(u, l)| (u / l).powi(2)).sum::<f64>() / n as f64;
        saturated += usize::from(u.iter().zip(&limits).any(|(u, l)| u.abs() >= 0.999 * l));
        let now = ["threshold", "residual", "statistical"].map(|k| health.alarms.get(k).copied().unwrap_or(false));
        for k in 0..3 {
            match onset {
                None if now[k] && !was[k] => false_alarms[k] += 1,
                Some(at) if now[k] && delays[k].is_none() => delays[k] = Some(t - at),
                _ => {}
            }
        }
        was = now;
        if trial.record > 0 && seq % trial.record as u64 == 0 {
            trace.t.push(t);
            trace.reference.push(full[0]);
            trace.y.push(truth.y.clone());
            trace.tilt.push(truth.tilt);
            trace.state.push(supervisor.state.name());
            trace.fault.push(injector.any_active());
            trace.u.push(u.clone());
            trace.truth.push(truth.state.clone());
            trace.alarms.push(now);
            trace.causes.push(health.causes.clone());
            trace.features.push(health.features.clone());
            trace.scale.push(mode.scale);
        }
        tick_times.push(begin.elapsed().as_secs_f64() * 1e6);
    }

    let at = |t: f64| (((t / dt).round() as usize).min(errors.len())).min(errors.len() - 1);
    let rms = |x: &[f64]| (x.iter().map(|e| e * e).sum::<f64>() / x.len() as f64).sqrt();
    let from = at(onset.unwrap_or(1.0));
    let last = at(suite.duration - criterion.window);
    let final_rms = rms(&errors[last..]);
    let steady = final_rms <= criterion.final_rms && tilts[last..].iter().all(|&x| x <= criterion.final_tilt);
    let outcome = match supervisor.state {
        _ if failed_at.is_some() => "failed",
        State::ControlledStop | State::Stopped => "controlled_stop",
        _ if steady => "recovered",
        _ => "off_target",
    };
    let inside_from = errors.iter().rposition(|&e| e > criterion.final_rms).map_or(0, |i| i + 1);
    let recovery_time = (outcome == "recovered")
        .then(|| (inside_from as f64 * dt - onset.unwrap_or(0.0)).max(0.0))
        .filter(|_| onset.is_some() && inside_from < errors.len());
    let diagnosis = supervisor.events.iter().find(|e| e.kind == "diagnosed").map(|e| e.detail.clone());
    Ok(Report {
        model: suite.model.clone(),
        scenario: trial.scenario.name.clone(),
        split: trial.split,
        seed: trial.seed,
        controller: trial.controller.into(),
        faults,
        onset,
        outcome,
        success: outcome == "recovered",
        failed_at,
        rmse: rms(&errors[from..]),
        max_error: errors[from..].iter().copied().fold(0.0, f64::max),
        final_rms,
        recovery_time,
        delays,
        false_alarms,
        quiet_time: onset.unwrap_or(suite.duration),
        diagnosis,
        cause,
        effort: effort / ticks as f64,
        saturated: saturated as f64 / ticks as f64,
        impact,
        restarts,
        rejected_values: rejected,
        events: std::mem::take(&mut supervisor.events),
        latency_us: Latency {
            control_median: quantile(&mut control_times, 0.5),
            control_p99: quantile(&mut control_times, 0.99),
            tick_median: quantile(&mut tick_times, 0.5),
            tick_p99: quantile(&mut tick_times, 0.99),
        },
        trace,
    })
}

/// CPU and memory of the three processes.
pub fn resources(rig: &Rig) -> [(&'static str, Usage); 3] {
    [("runtime", crate::child::usage(std::process::id())), ("simulation", rig.sim.usage()), ("control", rig.control.usage())]
}

pub fn quick(rig: &mut Rig) {
    rig.sim.deadline = Duration::from_secs(2);
    rig.control.deadline = Duration::from_secs(2);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn missions_start_at_rest_and_their_derivatives_fit() {
        for model in ["joint", "cartpole", "biped"] {
            let m = mission(model, 5);
            assert_eq!(m(0.0), [0.0; 3]);
            for t in [0.3, 0.7, 2.0, 5.0] {
                let h = 1e-5;
                assert!((m(t)[1] - (m(t + h)[0] - m(t - h)[0]) / (2.0 * h)).abs() < 1e-6);
                assert!((m(t)[2] - (m(t + h)[1] - m(t - h)[1]) / (2.0 * h)).abs() < 1e-5);
            }
        }
    }

    #[test]
    fn commands_are_checked() {
        let command = |seq, u: Vec<f64>| FromControl::Command(Command { v: VERSION, seq, u, health: Health::default() });
        assert_eq!(checked(command(3, vec![9.0, -9.0]), 3, &[1.0, 2.0]).unwrap().u, vec![1.0, -2.0]);
        assert!(checked(command(2, vec![0.0, 0.0]), 3, &[1.0, 2.0]).is_none());
        assert!(checked(command(3, vec![0.0]), 3, &[1.0, 2.0]).is_none());
        assert!(checked(command(3, vec![f64::NAN, 0.0]), 3, &[1.0, 2.0]).is_none());
    }
}
