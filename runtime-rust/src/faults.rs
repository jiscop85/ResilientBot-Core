//! Turns the faults of a trial into damage: on the plant, on the sensors and on the connection.

use std::collections::VecDeque;

use crate::protocol::{Channels, Plant};
use crate::rng::Rng;
use crate::scenario::{Amount, Fault, Kind, Trigger};

struct Active {
    fault: Fault,
    rng: Rng,
    since: Option<f64>,
    over: bool,
    frozen: Option<f64>,
}

pub struct Injector {
    items: Vec<Active>,
    actuators: usize,
    /// Observations on their way to the controller: time of measurement and values.
    queue: VecDeque<(f64, Channels)>,
    dt: f64,
}

fn fires(trigger: Trigger, t: f64, y: &[f64]) -> bool {
    let signal = |i: usize| y.get(i).copied().unwrap_or(0.0).abs();
    match trigger {
        Trigger::At(Amount::Fixed(at)) => t >= at - 1e-9,
        Trigger::At(Amount::Range(_)) => unreachable!("drawn before the trial"),
        Trigger::Above { index, level } => signal(index) > level,
        Trigger::Below { index, level } => signal(index) < level,
    }
}

impl Injector {
    pub fn new(faults: &[Fault], actuators: usize, dt: f64) -> Self {
        let items = faults.iter().map(|f| Active { fault: f.clone(), rng: Rng::new(f.seed), since: None, over: false, frozen: None }).collect();
        Injector { items, actuators, queue: VecDeque::new(), dt }
    }

    /// Starts and ends faults. Returns the kinds that changed, with their new state.
    pub fn update(&mut self, t: f64, y: &[f64]) -> Vec<(Kind, bool)> {
        let mut changes = vec![];
        for a in &mut self.items {
            match a.since {
                None if !a.over && fires(a.fault.start, t, y) => {
                    a.since = Some(t);
                    changes.push((a.fault.kind, true));
                }
                Some(since) => {
                    let timed_out = a.fault.duration.is_some_and(|d| t >= since + d - 1e-9);
                    if timed_out || a.fault.stop.is_some_and(|s| fires(s, t, y)) {
                        a.since = None;
                        a.over = true;
                        a.frozen = None;
                        changes.push((a.fault.kind, false));
                    }
                }
                None => {}
            }
        }
        changes
    }

    fn active(&self) -> impl Iterator<Item = &Fault> {
        self.items.iter().filter(|a| a.since.is_some()).map(|a| &a.fault)
    }

    pub fn any_active(&self) -> bool {
        self.active().next().is_some()
    }

    pub fn crash_requested(&mut self) -> bool {
        let mut crash = false;
        for a in &mut self.items {
            if a.fault.kind == Kind::ControllerCrash && a.since.is_some() {
                a.since = None;
                a.over = true;
                crash = true;
            }
        }
        crash
    }

    pub fn plant(&self) -> Plant {
        let mut p = Plant::healthy(self.actuators);
        for f in self.active() {
            let i = f.index;
            match f.kind {
                Kind::Effectiveness => p.effectiveness[i] *= f.severity,
                Kind::Saturation => p.limit[i] *= f.severity,
                Kind::Friction => p.friction[i] += f.severity,
                Kind::ExternalTorque => p.external[i] += f.severity,
                Kind::Payload => p.payload += f.severity,
                // The index of a push is its axis: 0 forwards, 1 sideways.
                Kind::Push => p.push[i] += f.severity,
                _ => {}
            }
        }
        p
    }

    /// Damages the sensors and the connection. Returns the time of measurement and the values that arrive at `t`;
    /// no time when nothing arrives.
    pub fn sense(&mut self, t: f64, mut channels: Channels) -> (Option<f64>, Channels) {
        for a in self.items.iter_mut().filter(|a| a.since.is_some()) {
            let Some(slot) = a.fault.channel.as_ref().and_then(|c| channels.get_mut(c)).and_then(|c| c.get_mut(a.fault.index)) else {
                continue;
            };
            match a.fault.kind {
                Kind::SensorBias => *slot = slot.map(|x| x + a.fault.severity),
                Kind::SensorNoise => {
                    let n = a.rng.normal();
                    *slot = slot.map(|x| x + a.fault.severity * n);
                }
                Kind::SensorDropout => {
                    if a.rng.unit() < a.fault.severity {
                        *slot = None;
                    }
                }
                Kind::SensorFreeze => {
                    a.frozen = a.frozen.or(*slot);
                    *slot = a.frozen;
                }
                _ => {}
            }
        }
        let empty: Channels = channels.iter().map(|(k, v)| (k.clone(), vec![None; v.len()])).collect();
        let delay = self.active().filter(|f| f.kind == Kind::CommDelay).map(|f| f.severity).fold(0.0, f64::max);
        let lost = self
            .items
            .iter_mut()
            .filter(|a| a.since.is_some() && a.fault.kind == Kind::CommLoss)
            .map(|a| a.rng.unit() < a.fault.severity)
            .fold(false, |all, one| all | one);
        if !lost {
            self.queue.push_back((t, channels));
        }
        let steps = (delay / self.dt).round() * self.dt;
        let mut newest = None;
        while self.queue.front().is_some_and(|(at, _)| *at <= t - steps + 1e-9) {
            newest = self.queue.pop_front();
        }
        match newest {
            Some((at, values)) => (Some(at), values),
            None => (None, empty),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fault(kind: Kind, severity: f64) -> Fault {
        let channel = matches!(kind, Kind::SensorBias | Kind::SensorNoise | Kind::SensorDropout | Kind::SensorFreeze).then(|| "q".to_string());
        Fault { kind, channel, index: 0, severity, start: Trigger::At(Amount::Fixed(0.1)), duration: Some(0.1), stop: None, seed: 3 }
    }

    fn run(kind: Kind, severity: f64) -> Vec<(Option<f64>, Option<f64>)> {
        let mut inj = Injector::new(&[fault(kind, severity)], 1, 0.01);
        (0..30)
            .map(|k| {
                let t = f64::from(k) * 0.01;
                inj.update(t, &[0.0]);
                let (at, c) = inj.sense(t, Channels::from([("q".to_string(), vec![Some(t)])]));
                (at, c["q"][0])
            })
            .collect()
    }

    #[test]
    fn sensor_faults_do_what_they_say_and_end() {
        let bias = run(Kind::SensorBias, 0.5);
        assert_eq!((bias[9].1, bias[25].1), (Some(0.09), Some(0.25)));
        assert!((bias[15].1.unwrap() - 0.65).abs() < 1e-12);
        let frozen = run(Kind::SensorFreeze, 1.0);
        assert!(frozen[10..20].iter().all(|x| x.1 == Some(0.1)) && frozen[21].1 == Some(0.21));
        let gone = run(Kind::SensorDropout, 1.0);
        assert!(gone[10..20].iter().all(|x| x.1.is_none()) && gone[21].1.is_some());
        let noise = run(Kind::SensorNoise, 0.1);
        assert!((noise[15].1.unwrap() - 0.15).abs() > 1e-6);
    }

    #[test]
    fn delay_keeps_the_time_of_measurement() {
        let late = run(Kind::CommDelay, 0.03);
        let (at, value) = late[15];
        assert!((at.unwrap() - 0.12).abs() < 1e-9 && at == value);
        assert!(late[11].0.is_none(), "nothing arrives while the first late message is on its way");
        assert!((late[25].0.unwrap() - 0.25).abs() < 1e-9, "after the fault the newest message counts");
    }

    #[test]
    fn lost_messages_arrive_as_missing() {
        let lost = run(Kind::CommLoss, 1.0);
        assert!(lost[10..20].iter().all(|x| x.0.is_none() && x.1.is_none()));
    }

    #[test]
    fn plant_faults_combine_and_conditions_trigger() {
        let mut slow = fault(Kind::Effectiveness, 0.5);
        slow.start = Trigger::Above { index: 0, level: 1.0 };
        slow.stop = Some(Trigger::Below { index: 0, level: 0.2 });
        slow.duration = None;
        let mut inj = Injector::new(&[slow.clone(), slow], 2, 0.01);
        inj.update(0.0, &[0.5]);
        assert_eq!(inj.plant(), Plant::healthy(2));
        inj.update(0.1, &[-1.5]);
        assert_eq!(inj.plant().effectiveness, vec![0.25, 1.0]);
        inj.update(0.2, &[0.1]);
        assert!(!inj.any_active());
        inj.update(0.3, &[1.5]);
        assert!(!inj.any_active(), "a fault happens once");
    }
}
