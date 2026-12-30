"""From raw trials to tables and figures.

    python -m resilientbot.analysis train     learns the detector from runs/dev
    python -m resilientbot.analysis report    writes results/ and media/ from runs/
"""

import csv
import json
import platform
import sys
from collections import Counter
from pathlib import Path

import matplotlib
import numpy as np

from .learning import GROUP_OF, GROUPS, Detector, load
from .statistics import holm, mcnemar, median_ratio, wilson

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
RUNS, RESULTS, MEDIA = ROOT / "runs", ROOT / "results", ROOT / "media"
MODELS = {"joint": "Smart joint", "cartpole": "Inverted pendulum", "biped": "Standing biped"}
UNIT = {"joint": "rad", "cartpole": "m", "biped": "m"}
DETECTORS = ["threshold", "residual", "statistical", "learned"]
CAUSE_GROUP = {"sensor": "sensor", "comm": "link", "actuator": "drive", "friction": "drive", "saturation": "drive", "external": "load", "payload": "load"}
INK, SOFT, GRID, BASE, GUARD, AWARE = "#16202b", "#5b6b7b", "#dfe5ea", "#a3b0bd", "#2f6fb0", "#d9640f"
KEYS = ["baseline", "guarded", "fault_aware"]
COLOURS = {"threshold": "#8494a4", "residual": "#d9640f", "statistical": "#2f6fb0", "learned": "#2c8a5b"}
plt.rcParams.update({"font.size": 10, "font.family": "DejaVu Sans", "text.color": INK, "axes.labelcolor": SOFT, "xtick.color": SOFT, "ytick.color": INK,
                     "axes.edgecolor": GRID, "grid.color": GRID, "axes.spines.top": False, "axes.spines.right": False, "axes.titlelocation": "left",
                     "axes.titleweight": "bold", "axes.titlesize": 11.5, "savefig.facecolor": "white"})


def train():
    RESULTS.mkdir(exist_ok=True)
    for model in MODELS:
        d = Detector.train(load(RUNS / "dev", model))
        d.save(RESULTS / f"detector-{model}.json")
        print(f"{model}: alarm level {float(d.level):.3f}")


def reports(model, split="test"):
    return json.loads((RUNS / f"{split}-{model}.json").read_text())


def compare(rows):
    """One line per scenario: all controllers on the same seeds, the fault-aware one tested against each of the others."""
    names, out = list(dict.fromkeys(r["scenario"] for r in rows)), []
    for name in names:
        by = {c: sorted((r for r in rows if r["scenario"] == name and r["controller"] == c), key=lambda r: r["seed"]) for c in KEYS}
        if len({tuple(r["seed"] for r in rs) for rs in by.values()}) != 1:
            raise ValueError(f"{name}: the trials are not paired")
        line = {"scenario": name, "trials": len(by["baseline"])}
        aware = by["fault_aware"]
        for other, p, ratio in (("baseline", "p", "rmse_ratio"), ("guarded", "p_guarded", "rmse_ratio_guarded")):
            line[p] = mcnemar([r["success"] for r in by[other]], [r["success"] for r in aware])
            both = [(x["rmse"], y["rmse"]) for x, y in zip(by[other], aware, strict=True) if x["failed_at"] is None and y["failed_at"] is None]
            line[ratio] = median_ratio(*zip(*both, strict=True)) if len(both) >= 5 else None
        for key, rs in by.items():
            times = [r["recovery_time"] for r in rs if r["recovery_time"] is not None]
            k = sum(r["success"] for r in rs)
            line[key] = {"success": k, "interval": wilson(k, len(rs)), "outcomes": dict(Counter(r["outcome"] for r in rs)),
                         "rmse_median": float(np.median([r["rmse"] for r in rs])), "max_error_median": float(np.median([r["max_error"] for r in rs])),
                         "falls": sum(r["failed_at"] is not None for r in rs), "recovery_time_median": float(np.median(times)) if times else None,
                         "effort": float(np.mean([r["effort"] for r in rs])), "saturated": float(np.mean([r["saturated"] for r in rs])),
                         "impact": float(np.mean([r["impact"] for r in rs if r["failed_at"] is not None])) if any(r["failed_at"] is not None for r in rs) else None}
        out.append(line)
    for name, corrected in (("p", "p_holm"), ("p_guarded", "p_guarded")):
        for line, p in zip(out, holm([x[name] for x in out]), strict=True):
            line[corrected] = float(p)
    return out


def detection(model, rows):
    """Every detector on the same held-out trials of the fault-aware system."""
    learned = Detector.read(RESULTS / f"detector-{model}.json")
    judged = {(t["scenario"], t["seed"]): learned.judge(t) for t in load(RUNS / "test", model)}
    rows = [r for r in rows if r["controller"] == "fault_aware"]
    out = {}
    for k, name in enumerate(DETECTORS):
        found, false, delays, faulty = 0, 0, [], 0
        per = {}
        for r in rows:
            if name == "learned":
                j = judged[r["scenario"], r["seed"]]
                delay, wrong = j["delay"], j["false_alarm"]
            else:
                delay, wrong = r["delays"][k], r["false_alarms"][k] > 0
            false += wrong
            if r["onset"] is not None:
                faulty += 1
                p = per.setdefault(r["scenario"], [0, 0])
                p[1] += 1
                if delay is not None:
                    found += 1
                    p[0] += 1
                    delays.append(delay)
        out[name] = {"recall": found / faulty, "precision": found / max(1, found + false), "false_alarm_trials": false, "trials": len(rows),
                     "delay_median": float(np.median(delays)), "delay_p90": float(np.percentile(delays, 90)), "per_scenario": per,
                     "quiet_hours": sum(r["quiet_time"] for r in rows) / 3600}
    return out, judged


def diagnosis(rows, judged):
    """Is the named group right, for trials with one kind of fault? With the stated confidence next to it."""
    result = {}
    for method in ("physics", "learned"):
        table, confident, right = np.zeros((4, 5), int), [], []
        for r in rows:
            truth = {GROUP_OF[f["kind"]] for f in r["faults"]}
            if r["controller"] != "fault_aware" or len(truth) != 1:
                continue
            if method == "physics":
                if r["cause"] is None:
                    continue
                name, p = r["cause"]
                group = CAUSE_GROUP.get(name, "unknown")
            else:
                j = judged[r["scenario"], r["seed"]]
                if j["group"] is None:
                    continue
                group, p = j["group"], j["confidence"]
            t = GROUPS.index(truth.pop()) - 1
            sure = p >= 0.7 and group != "unknown"
            table[t, GROUPS.index(group) - 1 if sure else 4] += 1
            confident.append(sure)
            if sure:
                right.append(group == GROUPS[t + 1])
        result[method] = {"table": table.tolist(), "judged": len(confident), "confident": float(np.mean(confident)), "right_when_confident": float(np.mean(right))}
    return result


# ---------------------------------------------------------------- figures


def success_figure(summary):
    fig, axes = plt.subplots(1, 3, figsize=(15, 8.6), gridspec_kw={"wspace": 0.8})
    for ax, (model, title) in zip(axes, MODELS.items(), strict=True):
        lines = summary[model]["scenarios"]
        for y, line in enumerate(lines):
            for key, colour, shift in (("baseline", BASE, -0.24), ("guarded", GUARD, 0.0), ("fault_aware", AWARE, 0.24)):
                k, (lo, hi) = line[key]["success"], line[key]["interval"]
                ax.plot([100 * lo, 100 * hi], [y + shift] * 2, color=colour, lw=1.6, solid_capstyle="round")
                ax.plot(100 * k / line["trials"], y + shift, "o", color=colour, ms=5.5)
        marks = [" *" * (x["p_holm"] < 0.05) + " +" * (x["p_guarded"] < 0.05) for x in lines]
        ax.set_yticks(range(len(lines)), [x["scenario"].replace("_", " ") + m for x, m in zip(lines, marks, strict=True)])
        ax.set_ylim(len(lines) - 0.4, -0.6)
        ax.set_xlim(-4, 104)
        ax.set_xlabel("trials that recover (%)")
        ax.set_title(title)
        ax.grid(axis="x", lw=0.7)
        ax.tick_params(length=0)
    axes[0].plot([], [], "o-", color=BASE, label="conventional controller")
    axes[0].plot([], [], "o-", color=GUARD, label="with the usual sensor checks")
    axes[0].plot([], [], "o-", color=AWARE, label="with diagnosis and recovery")
    n = summary["joint"]["scenarios"][0]["trials"]
    fig.legend(*axes[0].get_legend_handles_labels(), loc="upper left", bbox_to_anchor=(0.03, 1.0), ncol=3, frameon=False)
    fig.text(0.97, 0.955, f"{n} paired held-out trials, 95 % intervals. Difference to conventional *, to guarded +: p < 0.05 (Holm)", ha="right", color=SOFT, fontsize=9)
    fig.savefig(MEDIA / "success.png", dpi=140, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)


def detection_figure(summary):
    fig, axes = plt.subplots(1, 3, figsize=(13.5, 3.6), gridspec_kw={"wspace": 0.25}, sharey=True)
    for ax, (model, title) in zip(axes, MODELS.items(), strict=True):
        d = summary[model]["detection"]
        for y, name in enumerate(DETECTORS):
            x = d[name]
            ax.barh(y, 100 * x["recall"], 0.55, color=COLOURS[name])
            ax.text(100 * x["recall"] + 1.5, y, f"{100 * x['recall']:.0f} %, {1000 * x['delay_median']:.0f} ms\n{x['false_alarm_trials']} false in {x['trials']}",
                    va="center", fontsize=8.5, linespacing=1.25)
        ax.set_yticks(range(4), DETECTORS)
        ax.set_ylim(3.5, -0.5)
        ax.set_xlim(0, 135)
        ax.set_xticks([0, 50, 100])
        ax.set_xlabel("faults that raise an alarm (%), median delay")
        ax.set_title(title)
        ax.grid(axis="x", lw=0.7)
        ax.set_axisbelow(True)
        ax.tick_params(length=0)
    fig.savefig(MEDIA / "detection.png", dpi=140, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)


def stability_figure():
    fig, axes = plt.subplots(1, 3, figsize=(13.5, 4.1), sharey=True, gridspec_kw={"wspace": 0.08})
    counts = {}
    for ax, (name, title) in zip(axes, {"nominal": "Healthy", "weak_motor": "Motor gives 30 %", "angle_bias": "Angle sensor off by 0.08 rad"}.items(), strict=True):
        pair = [json.loads((RUNS / f"stability/{name}-{c}.json").read_text())["points"] for c in ("baseline", "fault_aware")]
        counts[name] = {"points": len(pair[0]), "baseline": sum(p[2] for p in pair[0]), "fault_aware": sum(p[2] for p in pair[1])}
        for (a, b, base), (_, _, aware) in zip(*pair, strict=True):
            colour, size = {(True, True): (SOFT, 34), (False, True): (AWARE, 48), (True, False): ("#2f6fb0", 48), (False, False): (GRID, 12)}[base, aware]
            ax.scatter(a, b, s=size, color=colour, lw=0)
        ax.set_title(title)
        ax.set_xlabel("start angle (rad)")
        ax.set_xticks([-0.5, 0, 0.5])
        ax.tick_params(length=0)
        ax.text(0.98, 0.97, f"{counts[name]['baseline']} / {counts[name]['fault_aware']}", transform=ax.transAxes, ha="right", va="top", fontsize=9, color=SOFT)
    axes[0].set_ylabel("start speed (rad/s)")
    for colour, label in ((SOFT, "both stay up"), (AWARE, "only with recovery"), ("#2f6fb0", "only the conventional one"), (GRID, "both fall")):
        axes[1].scatter([], [], color=colour, label=label)
    fig.legend(*axes[1].get_legend_handles_labels(), loc="upper center", bbox_to_anchor=(0.5, 1.06), ncol=4, frameon=False)
    fig.savefig(MEDIA / "stability.png", dpi=140, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)
    return counts


# ---------------------------------------------------------------- report


def table(head, body):
    return "\n".join(["| " + " | ".join(head) + " |", "|" + " --- |" * len(head), *("| " + " | ".join(map(str, row)) + " |" for row in body)])


def ratio(x):
    return "–" if x is None else f"{x[0]:.2f} ({x[1]:.2f}–{x[2]:.2f})"


def guard_overview(summary):
    """What remains of the gain when the conventional controller gets the usual sensor checks."""
    lines = [(MODELS[m], x) for m in MODELS for x in summary[m]["scenarios"]]
    better = [(m, x) for m, x in lines if x["p_guarded"] < 0.05 and x["fault_aware"]["success"] > x["guarded"]["success"]]
    worse = [(m, x) for m, x in lines if x["p_guarded"] < 0.05 and x["fault_aware"]["success"] < x["guarded"]["success"]]
    fewer = [(m, x) for m, x in lines if x["fault_aware"]["success"] < x["guarded"]["success"]]
    names = lambda xs: "; ".join(f"{m.lower()} {x['scenario']} ({x['guarded']['success']} → {x['fault_aware']['success']} of {x['trials']})" for m, x in xs) or "none"  # noqa: E731
    return ["Against the conventional controller with sensor checks (guarded):", "",
            f"- Significantly better in {len(better)}: {names(better)}.", f"- Significantly worse in {len(worse)}: {names(worse)}.",
            f"- Fewer successes, significant or not: {names(fewer)}.", ""]


def p_value(p):
    return "< 0.001" if p < 0.001 else f"{p:.3f}"


def limits(rows):
    """For scenarios with one fault: up to which severity does each controller succeed, and from where does it fail?"""
    out = []
    for name in dict.fromkeys(r["scenario"] for r in rows):
        line = {"scenario": name}
        for key in KEYS:
            rs = [r for r in rows if r["scenario"] == name and r["controller"] == key and len(r["faults"]) == 1 and r["faults"][0]["kind"] != "sensor_freeze"]
            good, bad = ([abs(r["faults"][0]["severity"]) for r in rs if r["success"] is won] for won in (True, False))
            line[key] = {"held": [min(good), max(good)] if good else None, "lost": [min(bad), max(bad)] if bad else None}
        if any(line[k]["lost"] for k in KEYS):
            out.append(line)
    return out


def missed(detection):
    """Alarms of each detector in the scenarios where the residual detector finds fewer than 90 % of the faults."""
    names = [n for n, (k, total) in detection["residual"]["per_scenario"].items() if k < 0.9 * total]
    return table(["Scenario", *DETECTORS], [[n, *("{}/{}".format(*detection[d]["per_scenario"][n]) for d in DETECTORS)] for n in names])


def overview(summary):
    """The short version, including every scenario in which the fault-aware system does worse."""
    lines = [(MODELS[m], x) for m in MODELS for x in summary[m]["scenarios"]]
    better = [(m, x) for m, x in lines if x["p_holm"] < 0.05 and x["fault_aware"]["success"] > x["baseline"]["success"]]
    worse = [(m, x) for m, x in lines if x["p_holm"] < 0.05 and x["fault_aware"]["success"] < x["baseline"]["success"]]
    fewer = [(m, x) for m, x in lines if x["fault_aware"]["success"] < x["baseline"]["success"]]
    larger = [(m, x) for m, x in lines if x["rmse_ratio"] and x["rmse_ratio"][1] > 1.005]
    lost = [(m, x) for m, x in lines if x["fault_aware"]["success"] < 0.9 * x["trials"]]
    names = lambda xs, f: "; ".join(f"{m.lower()} {x['scenario']} ({f(x)})" for m, x in xs) or "none"  # noqa: E731
    count = lambda x: f"{x['baseline']['success']} → {x['fault_aware']['success']} of {x['trials']}"  # noqa: E731
    aware = lambda x: f"{x['fault_aware']['success']} of {x['trials']}"  # noqa: E731
    factor = lambda x: f"{x['rmse_ratio'][0]:.2f}"  # noqa: E731
    return ["## Overview", "",
            f"- {len(lines)} scenarios. Success differs significantly in {len(better) + len(worse)}: "
            f"the fault-aware system is better in {len(better)} and worse in {len(worse)}.",
            f"- Significantly better: {names(better, count)}.",
            f"- Fewer successes than the conventional controller, significant or not: {names(fewer, count)}.",
            f"- Larger tracking error (interval of the RMSE ratio above 1): {names(larger, factor)}.",
            f"- Fewer than 90 % successes with fault handling: {names(lost, aware)}.", ""]


def write_report(summary):
    out = ["# Results of the held-out evaluation", "",
           "Written by `python -m resilientbot.analysis report`. Success criteria: `benchmarks/criteria.json`, fixed before this run. "
           "Every line compares three controllers on the same robots, missions, faults and random numbers: conventional, guarded (conventional with the usual sensor checks, "
           "added later, see `benchmarks/README.md`) and fault-aware. p: exact McNemar test, fault-aware against the other one, Holm-corrected within each robot. "
           "RMSE ratio: fault-aware / other controller, median over pairs in which neither fell, with a bootstrap interval; below 1 is better. "
           "A recovery time of 0 means that the error never left the allowed band. Falls: the pole or robot fell, or the joint or cart left its range.", "",
           *overview(summary), *guard_overview(summary)]
    for model, title in MODELS.items():
        s = summary[model]
        out += [f"## {title}", "", table(
            ["Scenario", "Conventional", "Guarded", "Fault-aware", "p, conventional", "p, guarded", "RMSE ratio, conventional", "RMSE ratio, guarded",
             f"Largest error, {UNIT[model]}", "Recovery time, s", "Falls"],
            [[x["scenario"], *(f"{x[k]['success']}/{x['trials']}" for k in KEYS), p_value(x["p_holm"]), p_value(x["p_guarded"]), ratio(x["rmse_ratio"]),
              ratio(x["rmse_ratio_guarded"]), " / ".join(f"{x[k]['max_error_median']:.3f}" for k in KEYS),
              " / ".join("–" if x[k]["recovery_time_median"] is None else f"{x[k]['recovery_time_median']:.2f}" for k in KEYS),
              " / ".join(str(x[k]["falls"]) for k in KEYS)] for x in s["scenarios"]]), "",
            table(["Detector", "Recall", "Precision", "Trials with a false alarm", "Median delay, ms", "90 % within, ms"],
                  [[n, f"{100 * d['recall']:.1f} %", f"{100 * d['precision']:.1f} %", f"{d['false_alarm_trials']} of {d['trials']}", f"{1000 * d['delay_median']:.0f}",
                    f"{1000 * d['delay_p90']:.0f}"] for n, d in s["detection"].items()]), "",
            "A false alarm is one before the fault or in a trial without a fault: {:.0f} minutes of robot time in total."
            .format(60 * s["detection"]["residual"]["quiet_hours"]), "",
            "Faults that are often missed (alarms / trials):", "", missed(s["detection"]), "",
            table(["Diagnosis of single faults", "Trials with an alarm", "Names a cause (≥ 0.7)", "Right when it does"],
                  [[n, d["judged"], f"{100 * d['confident']:.0f} %", f"{100 * d['right_when_confident']:.0f} %"] for n, d in s["diagnosis"].items()]), ""]
    spread = lambda x: "–" if x is None else f"{x[0]:.3g} to {x[1]:.3g}"  # noqa: E731
    out += ["## Where the limits are", "", "Severities of the held-out trials that each controller mastered and lost, for scenarios with one fault and at least one loss. "
            "Units: `docs/FAULT_MODELS.md`. Overlapping ranges mean that something else also decides, for example direction or moment. This table describes the "
            "trials afterwards, it was not part of the plan.", "",
            table(["Robot", "Scenario", "Conventional: mastered", "lost", "Guarded: mastered", "lost", "Fault-aware: mastered", "lost"],
                  [[MODELS[m], x["scenario"], *(spread(x[c][k]) for c in KEYS for k in ("held", "lost"))]
                   for m in MODELS for x in summary[m]["limits"]]), ""]
    r = summary["host"]
    out += ["## Cost on the host", "", f"{r['machine']}. Wall-clock times, no real-time guarantee.", "",
            table(["Robot", "Control, median / 99 %, µs", "Whole tick, median / 99 %, µs", "Peak memory: runtime, simulation, control, MB"],
                  [[MODELS[m], f"{r[m]['control_median']:.0f} / {r[m]['control_p99']:.0f}", f"{r[m]['tick_median']:.0f} / {r[m]['tick_p99']:.0f}",
                    ", ".join(f"{r[m]['memory'][k]:.0f}" for k in ("runtime", "simulation", "control"))] for m in MODELS]), ""]
    (RESULTS / "REPORT.md").write_text("\n".join(out))


def experiment(files, controllers, pairs, name, head):
    """A planned comparison of a few controllers: every pair (from, to, title) is tested in every scenario, with one Holm correction."""
    lines = []
    for model, rows in files:
        for scenario in dict.fromkeys(r["scenario"] for r in rows):
            by = {c: sorted((r for r in rows if r["scenario"] == scenario and r["controller"] == c), key=lambda r: r["seed"]) for c in controllers}
            if len({tuple(r["seed"] for r in rs) for rs in by.values()}) != 1:
                raise ValueError(f"{model} {scenario}: the trials are not paired")
            first = by[controllers[0]]
            line = {"model": model, "scenario": scenario, "trials": len(first), "first_seed": first[0]["seed"],
                    "success": {c: sum(r["success"] for r in rs) for c, rs in by.items()}, "comparisons": []}
            for a, b, _ in pairs:
                both = [(x["rmse"], y["rmse"]) for x, y in zip(by[a], by[b], strict=True) if x["failed_at"] is None and y["failed_at"] is None]
                line["comparisons"].append({"from": a, "to": b, "p": mcnemar([r["success"] for r in by[a]], [r["success"] for r in by[b]]),
                                            "rmse_ratio": median_ratio(*zip(*both, strict=True)) if len(both) >= 5 else None, "pairs_without_fall": len(both)})
            lines.append(line)
    every = [c for line in lines for c in line["comparisons"]]
    for c, p in zip(every, holm([c["p"] for c in every]), strict=True):
        c["p_holm"] = float(p)
    (RESULTS / f"{name}.json").write_text(json.dumps(lines, indent=1) + "\n")
    out = [*head, "", "The question, the controllers and the comparisons were fixed beforehand in `benchmarks/README.md`. "
           f"Seeds from {lines[0]['first_seed']} on, {lines[0]['trials']} trials for each line and controller. Simulation only.", "", "Recovered trials:", "",
           table(["Robot", "Scenario", *(c.replace("_", "-") for c in controllers)],
                 [[MODELS[x["model"]], x["scenario"], *(x["success"][c] for c in controllers)] for x in lines]), ""]
    for i, (a, b, title) in enumerate(pairs):
        out += [f"## {title}", "", f"`{b}` against `{a}`. RMSE ratio below 1: smaller error, only pairs in which neither fell.", "",
                table(["Robot", "Scenario", "p (Holm)", "RMSE ratio", "Pairs without a fall"],
                      [[MODELS[x["model"]], x["scenario"], p_value(x["comparisons"][i]["p_holm"]), ratio(x["comparisons"][i]["rmse_ratio"]),
                        x["comparisons"][i]["pairs_without_fall"]] for x in lines]), ""]
    (RESULTS / f"{name.upper()}.md").write_text("\n".join(out))
    print("\n".join(out))


def timing():
    files = [(m, json.loads(f.read_text())["reports"]) for m in MODELS for f in sorted((ROOT / "runs/timing").glob(f"{m}-*.json"))]
    experiment(files, ["guarded", "timed", "untimed", "fault_aware"],
               [("guarded", "timed", "Measurement times without a reaction"), ("untimed", "fault_aware", "Measurement times with a reaction"),
                ("guarded", "untimed", "Reaction without measurement times")],
               "timing", ["# Late and lost messages: which part helps?", "", "Written by `scripts/timing.sh`."])


def soft():
    experiment([("biped", json.loads((ROOT / "runs/soft/biped.json").read_text())["reports"])], ["guarded", "soft", "fault_aware"],
               [("guarded", "soft", "What low gains bring and cost"), ("soft", "fault_aware", "What is left for the diagnosis")],
               "soft", ["# Would low gains all the time be enough?", "", "Written by `scripts/soft.sh`."])


def report():
    for folder in (RESULTS, MEDIA):
        folder.mkdir(exist_ok=True)
    summary = {"host": {"machine": f"{platform.machine()}, {platform.system()}, Python {platform.python_version()}"}}
    with (RESULTS / "trials.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["model", "scenario", "seed", "controller", "outcome", "onset_s", "failed_at_s", "rmse", "max_error", "final_rms", "recovery_time_s", "delay_threshold_s",
                    "delay_residual_s", "delay_statistical_s", "cause", "cause_probability", "effort", "saturated", "impact_m_s", "faults"])
        for model in MODELS:
            data = reports(model)
            rows = data["reports"]
            detected, judged = detection(model, rows)
            summary[model] = {"criterion": data["criterion"], "scenarios": compare(rows), "limits": limits(rows), "detection": detected, "diagnosis": diagnosis(rows, judged)}
            latency = {k: float(np.median([r["latency_us"][k] for r in rows])) for k in rows[0]["latency_us"]}
            summary["host"][model] = latency | {"memory": {k: max(u["peak_megabytes"] for n, u in data["usage"] if n == k) for k in ("runtime", "simulation", "control")},
                                                "cpu_seconds": {k: sum(u["cpu_seconds"] for n, u in data["usage"] if n == k) for k in ("simulation", "control")}}
            short = lambda x: "" if x is None else f"{x:.6g}"  # noqa: E731
            for r in rows:
                cause = r["cause"] or ["", None]
                faults = "; ".join(f"{x['kind']}{'' if x['channel'] is None else ':' + x['channel']}[{x['index']}]={x['severity']:.4g}" for x in r["faults"])
                w.writerow([model, r["scenario"], r["seed"], r["controller"], r["outcome"], short(r["onset"]), short(r["failed_at"]), short(r["rmse"]), short(r["max_error"]),
                            short(r["final_rms"]), short(r["recovery_time"]), *map(short, r["delays"]), cause[0], short(cause[1]), short(r["effort"]), short(r["saturated"]),
                            short(r["impact"]), faults])
    summary["stability"] = stability_figure()
    success_figure(summary)
    detection_figure(summary)
    write_report(summary)
    (RESULTS / "summary.json").write_text(json.dumps(summary, indent=1))
    print((RESULTS / "REPORT.md").read_text())


if __name__ == "__main__":
    commands = {"train": train, "report": report, "timing": timing, "soft": soft}
    if len(sys.argv) != 2 or sys.argv[1] not in commands:
        sys.exit(__doc__)
    commands[sys.argv[1]]()
