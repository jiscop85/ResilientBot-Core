"""A learned fault detector, trained on development trials only.

Softmax regression on the signals that the control engine reports, with their largest values of the last 0.2 s. It is
deliberately small: the question is what learning adds to the physics-based residuals, not how large a network can be.
It runs on recorded trials, not inside the control loop.
"""

import json
import re
from pathlib import Path

import numpy as np
from scipy.optimize import minimize

# Kinds of faults, grouped by what a repair would look at.
GROUPS = ["none", "sensor", "link", "drive", "load"]
GROUP_OF = {"sensor_bias": "sensor", "sensor_noise": "sensor", "sensor_dropout": "sensor", "sensor_freeze": "sensor", "comm_delay": "link",
            "comm_loss": "link", "effectiveness": "drive", "friction": "drive", "saturation": "drive", "external_torque": "load",
            "payload": "load", "push": "load"}
MEMORY = 10   # samples of 0.02 s
FILE = re.compile(r"(?P<model>\w+)-(?P<scenario>\w+)-(?P<seed>\d+)-fault_aware\.json")


def expand(x):
    """Signals of a trial, one row per sample -> inputs of the detector."""
    size = np.log1p(np.abs(x) * SCALE[: x.shape[1]])
    padded = np.vstack([np.repeat(size[:1], MEMORY - 1, 0), size])
    windows = np.lib.stride_tricks.sliding_window_view(padded, MEMORY, axis=0)
    return np.hstack([size, windows.max(-1), windows.mean(-1)])


SCALE = np.full(32, 10.0)


def load(folder, model):
    """Trials of one model: inputs, true group per sample, times and scenario. Several faults at once count as the first one."""
    trials = []
    for path in sorted(Path(folder).glob(f"{model}-*-fault_aware.json")):
        d = json.loads(path.read_text())
        trace, report = d["trace"], d["report"]
        active = np.array(trace["fault"])
        kinds = [GROUP_OF[f["kind"]] for f in report["faults"]]
        label = np.where(active, GROUPS.index(kinds[0]) if kinds else 0, 0)
        trials.append({"x": expand(np.array(trace["features"])), "label": label, "t": np.array(trace["t"]), "onset": report["onset"],
                       "scenario": report["scenario"], "seed": report["seed"], "kinds": sorted(set(kinds)), "failed_at": report["failed_at"]})
    if not trials:
        raise FileNotFoundError(f"no trials of {model} in {folder}")
    return trials


class Detector:
    def __init__(self, mean, spread, W, level):
        self.mean, self.spread, self.W, self.level = map(np.asarray, (mean, spread, W, level))

    def probabilities(self, x):
        z = np.hstack([(x - self.mean) / self.spread, np.ones((len(x), 1))]) @ self.W
        z -= z.max(1, keepdims=True)
        p = np.exp(z)
        return p / p.sum(1, keepdims=True)

    @classmethod
    def train(cls, trials, penalty=1e-3):
        # After a fall the signals say nothing about the fault any more.
        keep = [(t["x"][k], t["label"][k]) for t in trials for k in [t["t"] < (t["failed_at"] or np.inf)]]
        x, y = np.vstack([a for a, _ in keep]), np.concatenate([b for _, b in keep])
        mean, spread = x.mean(0), x.std(0) + 1e-6
        A = np.hstack([(x - mean) / spread, np.ones((len(x), 1))])
        weight = np.array([1 / max(np.sum(y == g), 1) for g in range(len(GROUPS))])[y]
        weight /= weight.sum()
        target = np.eye(len(GROUPS))[y]

        def loss(w):
            W = w.reshape(A.shape[1], len(GROUPS))
            z = A @ W
            z -= z.max(1, keepdims=True)
            logp = z - np.log(np.exp(z).sum(1, keepdims=True))
            value = -np.sum(weight * (target * logp).sum(1)) + penalty * np.sum(W[:-1] ** 2)
            grad = A.T @ (weight[:, None] * (np.exp(logp) - target))
            grad[:-1] += 2 * penalty * W[:-1]
            return value, grad.ravel()

        W = minimize(loss, np.zeros(A.shape[1] * len(GROUPS)), jac=True, method="L-BFGS-B", options={"maxiter": 300}).x
        d = cls(mean, spread, W.reshape(A.shape[1], len(GROUPS)), 0.5)
        # The alarm level: higher than in any development trial before its fault.
        quiet = [1 - d.probabilities(t["x"])[t["t"] < (t["onset"] or np.inf), 0] for t in trials]
        d.level = np.array(min(0.999, max(0.5, max(q.max() for q in quiet if len(q)) + 1e-3)))
        return d

    def judge(self, trial):
        """Alarm delay, false alarm before the fault, and the group one second after the alarm."""
        p = self.probabilities(trial["x"])
        alarm = 1 - p[:, 0] > self.level
        onset = trial["onset"] if trial["onset"] is not None else np.inf
        before, after = alarm & (trial["t"] < onset), np.flatnonzero(alarm & (trial["t"] >= onset))
        out = {"false_alarm": bool(before.any()), "delay": None, "group": None, "confidence": None}
        if len(after):
            i = after[0]
            window = (trial["t"] >= trial["t"][i]) & (trial["t"] <= trial["t"][i] + 1.0) & alarm
            mean = p[window][:, 1:].mean(0)
            out |= {"delay": float(trial["t"][i] - onset), "group": GROUPS[1 + int(mean.argmax())], "confidence": float(mean.max() / mean.sum())}
        return out

    def save(self, path):
        data = {"groups": GROUPS, "memory": MEMORY, "level": float(self.level), "mean": self.mean.round(6).tolist(),
                "spread": self.spread.round(6).tolist(), "W": self.W.round(6).tolist()}
        Path(path).write_text(json.dumps(data))

    @classmethod
    def read(cls, path):
        d = json.loads(Path(path).read_text())
        return cls(d["mean"], d["spread"], d["W"], d["level"])
