"""Run one scenario with all controllers and plot what happens.

    python examples/compare.py examples/two_faults.json gyro_then_motor --seed 1001
    python examples/compare.py biped tilt_bias --seed 1004
"""

import argparse
import json
import subprocess
import tempfile
from pathlib import Path

import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
RUNTIME = ROOT / "build/runtime-rust/release/resilientbot"


def trial(suite, scenario, seed, controller):
    with tempfile.TemporaryDirectory() as folder:
        file = Path(folder) / "trace.json"
        subprocess.run([RUNTIME, "run", suite, "--scenario", scenario, "--seed", str(seed), "--controller", controller, "--trace", file, "--root", ROOT], check=True)
        result = json.loads(file.read_text())
    return result["trace"], [e["t"] for e in result["report"]["events"] if e["kind"].startswith("fault_")]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("suite", help="joint, cartpole, biped or a scenario file")
    p.add_argument("scenario")
    p.add_argument("--seed", type=int, default=1000)
    p.add_argument("--out", type=Path, default=Path("compare.png"))
    a = p.parse_args()
    fig, axes = plt.subplots(2, 1, figsize=(8, 5), sharex=True)
    for controller, colour in (("baseline", "#a3b0bd"), ("guarded", "#2f6fb0"), ("fault_aware", "#d9630f")):
        print(f"--- {controller}")
        x, changes = trial(a.suite, a.scenario, a.seed, controller)
        position = [y[0] for y in x["y"]]
        axes[0].plot(x["t"], position, color=colour, label=controller.replace("_", "-"))
        axes[1].plot(x["t"], x["tilt"], color=colour)
    for t in changes:
        for ax in axes:
            ax.axvline(t, color="#c0392b", lw=0.8, ls=":")
    axes[0].set_ylabel("position (rad or m)")
    axes[1].set_ylabel("tilt (rad)")
    axes[1].set_xlabel("time (s), dotted: a fault starts or ends")
    axes[0].legend(frameon=False)
    fig.savefig(a.out, dpi=130, bbox_inches="tight")
    print(a.out)


if __name__ == "__main__":
    main()
