//! A worker process that answers one line with one line, watched by a deadline in host time.

use std::fmt;
use std::io::{BufRead, BufReader, Write};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::mpsc::{channel, Receiver, RecvTimeoutError};
use std::time::Duration;

use serde::de::DeserializeOwned;
use serde::Serialize;

#[derive(Debug)]
pub enum LinkError {
    /// The process has ended or closed its output.
    Disconnected(String),
    /// No answer before the deadline of the watchdog.
    Timeout(String),
    /// The answer is not a valid message.
    Malformed(String),
}

impl fmt::Display for LinkError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            LinkError::Disconnected(who) => write!(f, "{who} is gone"),
            LinkError::Timeout(who) => write!(f, "{who} did not answer in time"),
            LinkError::Malformed(what) => write!(f, "malformed message: {what}"),
        }
    }
}

impl std::error::Error for LinkError {}

pub struct Worker {
    name: String,
    command: Vec<String>,
    child: Child,
    stdin: ChildStdin,
    lines: Receiver<String>,
    pub deadline: Duration,
}

/// CPU time and peak memory of a process, from /proc. Zero where /proc does not exist.
#[derive(Debug, Clone, Copy, Default, serde::Serialize)]
pub struct Usage {
    pub cpu_seconds: f64,
    pub peak_megabytes: f64,
}

pub fn usage(pid: u32) -> Usage {
    let stat = std::fs::read_to_string(format!("/proc/{pid}/stat")).unwrap_or_default();
    let after = stat.rsplit(')').next().unwrap_or("");
    let ticks: f64 = after.split_whitespace().skip(11).take(2).filter_map(|x| x.parse::<f64>().ok()).sum();
    let status = std::fs::read_to_string(format!("/proc/{pid}/status")).unwrap_or_default();
    let peak = status
        .lines()
        .find_map(|l| l.strip_prefix("VmHWM:"))
        .and_then(|l| l.split_whitespace().next())
        .and_then(|x| x.parse::<f64>().ok())
        .unwrap_or(0.0);
    Usage { cpu_seconds: ticks / 100.0, peak_megabytes: peak / 1024.0 }
}

impl Worker {
    pub fn start(name: &str, command: &[String]) -> std::io::Result<Self> {
        let mut child =
            Command::new(&command[0]).args(&command[1..]).stdin(Stdio::piped()).stdout(Stdio::piped()).stderr(Stdio::inherit()).spawn()?;
        let stdin = child.stdin.take().expect("piped");
        let stdout = child.stdout.take().expect("piped");
        let (send, lines) = channel();
        std::thread::spawn(move || {
            for line in BufReader::new(stdout).lines() {
                let Ok(line) = line else { break };
                if send.send(line).is_err() {
                    break;
                }
            }
        });
        Ok(Worker { name: name.into(), command: command.to_vec(), child, stdin, lines, deadline: Duration::from_secs(20) })
    }

    pub fn ask<Q: Serialize, A: DeserializeOwned>(&mut self, question: &Q) -> Result<A, LinkError> {
        let mut line = serde_json::to_string(question).map_err(|e| LinkError::Malformed(e.to_string()))?;
        line.push('\n');
        self.ask_raw(&line)
    }

    pub fn ask_raw<A: DeserializeOwned>(&mut self, line: &str) -> Result<A, LinkError> {
        self.stdin.write_all(line.as_bytes()).and_then(|()| self.stdin.flush()).map_err(|_| LinkError::Disconnected(self.name.clone()))?;
        let answer = self.lines.recv_timeout(self.deadline).map_err(|e| match e {
            RecvTimeoutError::Timeout => LinkError::Timeout(self.name.clone()),
            RecvTimeoutError::Disconnected => LinkError::Disconnected(self.name.clone()),
        })?;
        serde_json::from_str(&answer).map_err(|e| {
            let start: String = answer.chars().take(160).collect();
            LinkError::Malformed(format!("{e} in {start:?} from {}", self.name))
        })
    }

    /// Replaces a dead or silent process by a new one. The caller has to configure it again.
    pub fn restart(&mut self) -> std::io::Result<()> {
        self.kill();
        let fresh = Worker::start(&self.name, &self.command)?;
        let deadline = self.deadline;
        *self = fresh;
        self.deadline = deadline;
        Ok(())
    }

    pub fn kill(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }

    pub fn usage(&self) -> Usage {
        usage(self.child.id())
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        self.kill();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::{json, Value};

    fn sh(script: &str) -> Worker {
        Worker::start("test", &["sh".into(), "-c".into(), script.into()]).unwrap()
    }

    #[test]
    fn answers_errors_and_restart() {
        let mut echo = sh("exec cat");
        assert_eq!(echo.ask::<_, Value>(&json!({"a": 1})).unwrap(), json!({"a": 1}));
        echo.kill();
        assert!(matches!(echo.ask::<_, Value>(&json!(1)), Err(LinkError::Disconnected(_))));
        echo.restart().unwrap();
        assert_eq!(echo.ask::<_, Value>(&json!(2)).unwrap(), json!(2));

        let mut noise = sh("while read x; do echo '{broken'; done");
        assert!(matches!(noise.ask::<_, Value>(&json!(1)), Err(LinkError::Malformed(_))));

        let mut silent = sh("sleep 30");
        silent.deadline = Duration::from_millis(50);
        assert!(matches!(silent.ask::<_, Value>(&json!(1)), Err(LinkError::Timeout(_))));
    }
}
