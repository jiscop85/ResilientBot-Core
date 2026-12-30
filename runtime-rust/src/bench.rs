//! Many paired trials: the same seed gives all controllers the same robot, mission and faults.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

use serde::Serialize;

use crate::child::Usage;
use crate::scenario::{Split, Suite};
use crate::trial::{resources, run, Criterion, Report, Rig, Trial};

pub const CONTROLLERS: [&str; 3] = ["baseline", "guarded", "fault_aware"];

/// Development and held-out seeds never overlap.
pub fn first_seed(split: Split) -> u64 {
    match split {
        Split::Dev => 1_000,
        Split::Test => 900_000,
    }
}

pub struct Plan<'a> {
    pub root: &'a Path,
    pub suite: &'a Suite,
    pub criterion: &'a Criterion,
    pub split: Split,
    pub trials: u64,
    pub jobs: usize,
    pub only: Option<&'a str>,
    pub controllers: &'a [&'a str],
    /// First seed; the default depends on the split.
    pub first_seed: Option<u64>,
    /// Folder for a thinned trace of every trial, for the learned detector.
    pub traces: Option<PathBuf>,
}

#[derive(Serialize)]
pub struct Outcome {
    pub reports: Vec<Report>,
    pub usage: Vec<(&'static str, Usage)>,
}

pub fn bench(plan: &Plan) -> Result<Outcome, String> {
    let mut work = vec![];
    for s in plan.suite.scenarios.iter().filter(|s| plan.only.is_none_or(|o| o == s.name) && (plan.split == Split::Test || !s.held_out)) {
        for i in 0..plan.trials {
            for &c in plan.controllers {
                work.push((s, plan.first_seed.unwrap_or(first_seed(plan.split)) + i, c));
            }
        }
    }
    let (next, done, usage, broken) = (AtomicUsize::new(0), Mutex::new(vec![]), Mutex::new(vec![]), Mutex::new(None));
    std::thread::scope(|scope| {
        for _ in 0..plan.jobs.max(1) {
            scope.spawn(|| {
                let mut rig = match Rig::start(plan.root) {
                    Ok(r) => r,
                    Err(e) => {
                        *broken.lock().unwrap() = Some(format!("cannot start the processes: {e}"));
                        return;
                    }
                };
                loop {
                    let i = next.fetch_add(1, Ordering::Relaxed);
                    let Some(&(scenario, seed, controller)) = work.get(i) else { break };
                    if broken.lock().unwrap().is_some() {
                        break;
                    }
                    let trial = Trial {
                        suite: plan.suite,
                        scenario,
                        split: plan.split,
                        seed,
                        controller,
                        initial: vec![],
                        record: if plan.traces.is_some() { 10 } else { 0 },
                    };
                    match run(&mut rig, &trial, plan.criterion) {
                        Ok(report) => {
                            if let Some(folder) = plan.traces.as_ref().filter(|_| controller == "fault_aware") {
                                let file = folder.join(format!("{}-{}-{seed}-{controller}.json", plan.suite.model, scenario.name));
                                let body = serde_json::json!({"report": &report, "trace": &report.trace});
                                if let Err(e) = std::fs::write(&file, body.to_string()) {
                                    *broken.lock().unwrap() = Some(format!("{}: {e}", file.display()));
                                }
                            }
                            let mut d = done.lock().unwrap();
                            d.push((i, Report { trace: Default::default(), ..report }));
                            if d.len() % 100 == 0 {
                                tracing::info!("{} of {} trials", d.len(), work.len());
                            }
                        }
                        Err(e) => *broken.lock().unwrap() = Some(format!("{} seed {seed} {controller}: {e}", scenario.name)),
                    }
                }
                usage.lock().unwrap().extend(resources(&rig));
            });
        }
    });
    if let Some(e) = broken.into_inner().unwrap() {
        return Err(e);
    }
    let mut reports = done.into_inner().unwrap();
    reports.sort_by_key(|(i, _)| *i);
    Ok(Outcome { reports: reports.into_iter().map(|(_, r)| r).collect(), usage: usage.into_inner().unwrap() })
}
