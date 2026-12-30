"""Whole trials: runtime, simulation and control engine as separate processes."""

import csv
import json
import os
import stat
import subprocess
import sys

import numpy as np
import pytest
from conftest import ENGINE, ROOT, RUNTIME


def events(result, kind):
    return [e["detail"] for e in result["report"]["events"] if e["kind"] == kind]


@pytest.mark.parametrize("model", ["joint", "cartpole", "biped"])
def test_nominal_operation_is_quiet(runtime, model):
    r = runtime(model, "nominal")["report"]
    assert r["success"] and r["false_alarms"][1] == 0 and not r["events"]


def test_a_trial_repeats_exactly(runtime):
    a, b = (runtime("cartpole", "angle_noise", seed=1005) for _ in range(2))
    assert a["trace"]["truth"] == b["trace"]["truth"] and a["trace"]["features"] == b["trace"]["features"]


def test_both_controllers_get_the_same_robot_mission_and_fault(runtime):
    a, b = (runtime("joint", "encoder_bias", c, seed=1007) for c in ("baseline", "fault_aware"))
    assert a["report"]["faults"] == b["report"]["faults"]
    assert a["trace"]["reference"] == b["trace"]["reference"]
    before = [i for i, t in enumerate(a["trace"]["t"]) if t < a["report"]["onset"]]
    assert np.allclose([a["trace"]["y"][i] for i in before], [b["trace"]["y"][i] for i in before], atol=2e-3)


def test_recovery_follows_the_state_machine(runtime):
    r = runtime("joint", "encoder_freeze", seed=1001)
    states = events(r, "state")
    assert [s.split(":")[0] for s in states[:3]] == ["normal -> degraded", "degraded -> recovery", "recovery -> normal"]
    assert events(r, "accommodate")[0].startswith("sensor:q_link") and r["report"]["success"]
    assert not runtime("joint", "encoder_freeze", "baseline", seed=1001)["report"]["success"]


def test_a_dead_motor_ends_in_a_controlled_stop_that_does_not_drop_the_link(runtime):
    for seed in range(1000, 1012):
        r = runtime("joint", "motor_nearly_dead", seed=seed)
        if r["report"]["outcome"] == "controlled_stop":
            speed = [abs(y[1]) for y, s in zip(r["trace"]["y"], r["trace"]["state"], strict=True) if s in ("controlled_stop", "stopped")]
            assert max(speed) < 6.0   # let go, it would swing through its lowest point much faster than it does here
            return
    pytest.fail("no controlled stop in twelve trials")


def custom(tmp_path, faults, duration=3.0):
    """A copy of the repository's configuration with one scenario of its own."""
    (tmp_path / "scenarios").mkdir()
    (tmp_path / "benchmarks").mkdir()
    (tmp_path / "benchmarks/criteria.json").write_text((ROOT / "benchmarks/criteria.json").read_text())
    suite = {"model": "joint", "control_dt": 0.002, "duration": duration, "scenarios": [{"name": "own", "faults": faults}]}
    (tmp_path / "scenarios/joint.json").write_text(json.dumps(suite))
    return tmp_path


def test_a_crashed_control_process_is_restarted(runtime, tmp_path, monkeypatch):
    monkeypatch.setenv("RB_CONTROL", str(ENGINE))
    root = custom(tmp_path, [{"kind": "controller_crash", "severity": 1, "start": {"at": 1.5}}], 5.0)
    for controller in ("baseline", "fault_aware"):
        r = runtime("joint", "own", controller, root=root)
        assert r["report"]["restarts"] == 1 and events(r, "process_restart") and r["report"]["success"]


def test_faults_can_start_and_stop_on_conditions(runtime, tmp_path, monkeypatch):
    monkeypatch.setenv("RB_CONTROL", str(ENGINE))
    fault = {"kind": "external_torque", "severity": 1.5, "start": {"above": {"index": 0, "level": 0.2}}, "stop": {"below": {"index": 0, "level": 0.1}}}
    r = runtime("joint", "own", root=custom(tmp_path, [fault], 8.0))
    on, off = events(r, "fault_on"), events(r, "fault_off")
    assert len(on) == 1 and len(off) == 1
    q = {round(t, 3): y[0] for t, y in zip(r["trace"]["t"], r["trace"]["y"], strict=True)}
    assert abs(q[min(q, key=lambda t: abs(t - r["report"]["onset"]))]) > 0.19


def fake_engine(tmp_path, body):
    script = tmp_path / "engine.py"
    script.write_text(f"#!{sys.executable}\nimport json, subprocess, sys\nreal = subprocess.Popen([{str(ENGINE)!r}], stdin=-1, stdout=-1, text=True)\n"
                      "n = 0\nfor line in sys.stdin:\n    n += 1\n    real.stdin.write(line)\n    real.stdin.flush()\n    reply = real.stdout.readline()\n"
                      f"    {body}\n    sys.stdout.write(reply)\n    sys.stdout.flush()\n")
    script.chmod(script.stat().st_mode | stat.S_IEXEC)
    return str(script)


def test_unusable_commands_are_held_back(runtime, tmp_path, monkeypatch):
    # Every 50th command has the wrong number of actuators.
    monkeypatch.setenv("RB_CONTROL", fake_engine(tmp_path, "m = json.loads(reply)\n    if n % 50 == 0: m['u'] = [1.0, 2.0]\n    reply = json.dumps(m) + '\\n'"))
    r = runtime("joint", "nominal")
    assert len(events(r, "bad_command")) == 80 and r["report"]["success"]


def test_garbage_from_the_engine_ends_in_an_error_not_in_a_wrong_result(tmp_path):
    env = os.environ | {"RB_CONTROL": fake_engine(tmp_path, "reply = 'garbage\\n' if n > 1 else reply")}
    done = subprocess.run([RUNTIME, "run", "joint", "--root", ROOT], capture_output=True, text=True, env=env, timeout=60)
    assert done.returncode != 0 and "malformed" in done.stderr


def test_help_and_the_example_with_its_own_scenario_file(tmp_path):
    text = subprocess.run([RUNTIME, "--help"], capture_output=True, text=True, check=True).stdout
    assert "scenario file of your own" in text
    picture = tmp_path / "compare.png"
    command = [sys.executable, ROOT / "examples/compare.py", ROOT / "examples/two_faults.json", "gyro_then_motor", "--seed", "1001", "--out", picture]
    done = subprocess.run(command, capture_output=True, text=True, check=True, env=os.environ | {"MPLBACKEND": "Agg"})
    assert picture.exists() and "recovered" in done.stdout


@pytest.mark.parametrize("trial", [
    ("joint", "encoder_bias", 900000, "fault_aware"), ("joint", "friction", 900001, "baseline"), ("cartpole", "gyro_bias", 900002, "fault_aware"),
    ("cartpole", "weak_motor", 900003, "fault_aware"), ("biped", "tilt_bias", 900004, "fault_aware"), ("biped", "message_delay", 900005, "fault_aware"),
    ("biped", "encoder_bias", 900006, "guarded")])
def test_published_trials_can_be_repeated(runtime, trial):
    with (ROOT / "results/trials.csv").open(newline="") as f:
        row = next(r for r in csv.DictReader(f) if (r["model"], r["scenario"], int(r["seed"]), r["controller"]) == trial)
    model, scenario, seed, controller = trial
    report = runtime(model, scenario, controller, seed, split="test")["report"]
    assert report["outcome"] == row["outcome"]
    # Another processor or mathematical library may change the last digits, which contact and feedback pass on.
    assert report["rmse"] == pytest.approx(float(row["rmse"]), rel=0.02)


def test_measurement_times_reduce_the_error_of_late_messages(runtime):
    error = {c: runtime("joint", "message_delay", c, 1001)["report"]["rmse"] for c in ("guarded", "timed", "untimed", "fault_aware")}
    assert error["timed"] < 0.2 * error["guarded"]
    assert error["fault_aware"] < 0.2 * error["untimed"]


def test_low_gains_all_the_time_survive_late_messages_but_exist_for_the_biped_only(runtime):
    assert runtime("biped", "message_delay", "guarded", 1001)["report"]["outcome"] != "recovered"
    assert runtime("biped", "message_delay", "soft", 1001)["report"]["outcome"] == "recovered"
    with pytest.raises(Exception, match="soft|returned non-zero"):
        runtime("joint", "nominal", "soft", 1001)
