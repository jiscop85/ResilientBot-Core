use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use resilientbot::bench::{bench, first_seed, Plan, CONTROLLERS};
use resilientbot::scenario::{Split, Suite};
use resilientbot::trial::{describe, run, Criterion, Rig, Trial};

const USAGE: &str = "\
resilientbot <command> <model> [options]      models: joint, cartpole, biped, or a scenario file of your own (.json)

  run    one trial                --scenario NAME [--seed N] [--controller baseline|guarded|soft|timed|untimed|fault_aware] [--trace FILE] [--initial a,b,..]
  bench  many paired trials       [--split dev|test] [--trials N] [--jobs N] [--scenario NAME] [--seed FIRST] [--controllers a,b,..] [--out FILE] [--traces FOLDER]
  sweep  start states on a grid   --scenario NAME [--controller ..] --grid i:from:to:steps,j:from:to:steps --out FILE
  info   gains and linear analysis of the control engine

  --root FOLDER   the repository, default: the current folder
  RUST_LOG=debug  shows every change of state";

struct Args {
    words: Vec<String>,
    options: BTreeMap<String, String>,
}

impl Args {
    fn parse() -> Result<Self, String> {
        let (mut words, mut options, mut it) = (vec![], BTreeMap::new(), std::env::args().skip(1));
        while let Some(a) = it.next() {
            if let Some(name) = a.strip_prefix("--") {
                options.insert(name.to_string(), it.next().ok_or(format!("--{name} needs a value"))?);
            } else {
                words.push(a);
            }
        }
        Ok(Args { words, options })
    }

    fn get(&self, name: &str) -> Option<&str> {
        self.options.get(name).map(String::as_str)
    }

    fn number(&self, name: &str, default: u64) -> Result<u64, String> {
        self.get(name).map_or(Ok(default), |x| x.parse().map_err(|_| format!("--{name}: {x} is not a number")))
    }
}

struct Axis {
    index: usize,
    from: f64,
    to: f64,
    steps: usize,
}

impl Axis {
    fn values(&self) -> impl Iterator<Item = f64> + '_ {
        (0..self.steps).map(|i| self.from + (self.to - self.from) * i as f64 / (self.steps - 1) as f64)
    }
}

fn grid(text: &str) -> Result<Vec<Axis>, String> {
    let bad = || format!("--grid: {text} is not i:from:to:steps,j:from:to:steps");
    let axes: Option<Vec<Axis>> = text
        .split(',')
        .map(|part| {
            let p: Vec<&str> = part.split(':').collect();
            let [i, a, b, n] = p.as_slice() else { return None };
            Some(Axis { index: i.parse().ok()?, from: a.parse().ok()?, to: b.parse().ok()?, steps: n.parse().ok().filter(|&n| n >= 2)? })
        })
        .collect();
    axes.filter(|a| a.len() == 2).ok_or_else(bad)
}

fn write(path: &Path, value: &serde_json::Value) -> Result<(), String> {
    if let Some(p) = path.parent() {
        std::fs::create_dir_all(p).map_err(|e| e.to_string())?;
    }
    std::fs::write(path, value.to_string()).map_err(|e| format!("{}: {e}", path.display()))
}

fn work() -> Result<(), String> {
    if std::env::args().skip(1).any(|a| a == "--help" || a == "-h" || a == "help") {
        println!("{USAGE}");
        return Ok(());
    }
    let args = Args::parse()?;
    let known = ["root", "scenario", "seed", "controller", "trace", "initial", "split", "trials", "jobs", "out", "traces", "grid", "controllers"];
    if let Some(x) = args.options.keys().find(|k| !known.contains(&k.as_str())) {
        return Err(format!("unknown option --{x}\n\n{USAGE}"));
    }
    let [command, model] = args.words.as_slice() else { return Err(USAGE.into()) };
    let root = PathBuf::from(args.get("root").unwrap_or("."));
    let suite = Suite::load(&if model.ends_with(".json") { PathBuf::from(model) } else { root.join(format!("scenarios/{model}.json")) })?;
    let text = std::fs::read_to_string(root.join("benchmarks/criteria.json")).map_err(|e| format!("benchmarks/criteria.json: {e}"))?;
    let criteria: BTreeMap<String, Criterion> = serde_json::from_str(&text).map_err(|e| e.to_string())?;
    let criterion = criteria.get(&suite.model).ok_or("no criterion for this model")?;
    let split = match args.get("split").unwrap_or("dev") {
        "dev" => Split::Dev,
        "test" => Split::Test,
        other => return Err(format!("no split {other}")),
    };
    let start = || Rig::start(&root).map_err(|e| format!("cannot start the processes, is everything built? {e}"));

    match command.as_str() {
        "run" | "info" => {
            let name = args.get("scenario").unwrap_or("nominal");
            let scenario = suite.find(name).ok_or_else(|| {
                format!("no scenario {name}; there are: {}", suite.scenarios.iter().map(|s| s.name.as_str()).collect::<Vec<_>>().join(", "))
            })?;
            let initial = args
                .get("initial")
                .map_or(Ok(vec![]), |x| x.split(',').map(str::parse).collect::<Result<Vec<f64>, _>>())
                .map_err(|e| e.to_string())?;
            let controller = args.get("controller").unwrap_or("fault_aware");
            let trace = args.get("trace");
            let trial = Trial {
                suite: &suite,
                scenario,
                split,
                seed: args.number("seed", first_seed(split))?,
                controller,
                initial,
                record: if trace.is_some() { 5 } else { 0 },
            };
            let mut rig = start()?;
            if command == "info" {
                println!("{}", serde_json::to_string_pretty(&describe(&mut rig, &trial).map_err(|e| e.to_string())?).unwrap_or_default());
                return Ok(());
            }
            let report = run(&mut rig, &trial, criterion).map_err(|e| e.to_string())?;
            for e in &report.events {
                println!("{:8.3} s  {:16} {}", e.t, e.kind, e.detail);
            }
            println!("{}: rmse {:.4}, largest error {:.4}, final rms {:.4}", report.outcome, report.rmse, report.max_error, report.final_rms);
            if let Some(file) = trace {
                write(Path::new(file), &serde_json::json!({"report": &report, "trace": &report.trace}))?;
            }
        }
        "sweep" => {
            let axes = grid(args.get("grid").ok_or("--grid is missing")?)?;
            let name = args.get("scenario").unwrap_or("nominal");
            let scenario = suite.find(name).ok_or(format!("no scenario {name}"))?;
            let controller = args.get("controller").unwrap_or("fault_aware");
            let mut rig = start()?;
            let mut points = vec![];
            for a in axes[0].values() {
                for b in axes[1].values() {
                    let mut initial = vec![0.0; axes[0].index.max(axes[1].index) + 1];
                    initial[axes[0].index] = a;
                    initial[axes[1].index] = b;
                    let trial = Trial { suite: &suite, scenario, split, seed: first_seed(split), controller, initial, record: 0 };
                    let r = run(&mut rig, &trial, criterion).map_err(|e| e.to_string())?;
                    points.push(serde_json::json!([a, b, r.failed_at.is_none()]));
                }
            }
            let kept = points.iter().filter(|p| p[2] == true).count();
            println!("{name}, {controller}: {kept} of {} start states stay up", points.len());
            if let Some(out) = args.get("out") {
                write(Path::new(out), &serde_json::json!({"scenario": name, "controller": controller, "points": points}))?;
            }
        }
        "bench" => {
            let traces = args.get("traces").map(PathBuf::from);
            if let Some(t) = &traces {
                std::fs::create_dir_all(t).map_err(|e| e.to_string())?;
            }
            let controllers: Vec<&str> = args.get("controllers").map_or(CONTROLLERS.to_vec(), |x| x.split(',').collect());
            let plan = Plan {
                root: &root,
                suite: &suite,
                criterion,
                split,
                trials: args.number("trials", 30)?,
                jobs: args.number("jobs", 1)? as usize,
                only: args.get("scenario"),
                controllers: &controllers,
                first_seed: args.get("seed").map(str::parse).transpose().map_err(|_| "--seed needs a number")?,
                traces,
            };
            let done = bench(&plan)?;
            for s in &suite.scenarios {
                let count = |c: &str| {
                    let r: Vec<_> = done.reports.iter().filter(|r| r.scenario == s.name && r.controller == c).collect();
                    (r.iter().filter(|r| r.success).count(), r.len(), r.iter().map(|r| r.rmse).sum::<f64>() / r.len().max(1) as f64)
                };
                let parts: Vec<_> = controllers.iter().map(|&c| (c, count(c))).filter(|(_, n)| n.1 > 0).collect();
                if !parts.is_empty() {
                    let text: Vec<_> = parts.iter().map(|(c, (k, n, e))| format!("{c} {k:3}/{n} rmse {e:.4}")).collect();
                    println!("{:26} {}", s.name, text.join("   "));
                }
            }
            if let Some(out) = args.get("out") {
                write(
                    Path::new(out),
                    &serde_json::json!({"model": model, "split": split, "criterion": criterion, "reports": done.reports, "usage": done.usage}),
                )?;
            }
        }
        _ => return Err(USAGE.into()),
    }
    Ok(())
}

fn main() -> ExitCode {
    let filter = tracing_subscriber::EnvFilter::try_from_default_env().unwrap_or_else(|_| "info".into());
    tracing_subscriber::fmt().with_env_filter(filter).with_writer(std::io::stderr).without_time().init();
    match work() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}
