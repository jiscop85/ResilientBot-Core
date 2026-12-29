"""Records the demonstration: the same robot, mission and fault with both controllers, side by side.

    pip install cairocffi, and ffmpeg
    MUJOCO_GL=egl python scripts/film.py [--stills]

Everything that is shown was simulated by the complete system for this film: the trials run first and are drawn afterwards.
"""

import json
import os
import subprocess
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import cairocffi as cairo
import mujoco
import numpy as np
from resilientbot.robots import make

ROOT = Path(__file__).resolve().parents[1]
W, H, FPS = 1280, 720, 25
VIEW = (616, 386)
INK, SOFT, LINE, PAPER, BASE, AWARE, FAULT = ((22, 32, 43), (91, 107, 123), (223, 229, 234), (255, 255, 255), (132, 148, 164), (217, 100, 15), (196, 43, 43))
STATES = {"normal": (44, 138, 91), "degraded": (226, 168, 32), "recovery": (47, 111, 176), "controlled_stop": (130, 72, 160), "stopped": (130, 72, 160), "failed": FAULT}
# model, scenario, seed, first and last second, title, what goes wrong, plotted signal and its largest value, camera.
# These are development trials, chosen because they show one effect clearly. How often each happens: results/REPORT.md.
JOINT, CART, BIPED = (1.05, 90, -6, (0, 0, -0.10)), (2.35, 90, -8, (0, 0, 0.30)), (2.45, 128, -10, (0, 0, 0.60))
SCENES = [
    ("joint", "encoder_freeze", 1001, 1.6, 6.4, "Smart joint", "the encoder freezes", ("joint angle, rad", 2.0), JOINT),
    ("cartpole", "gyro_bias", 1000, 1.8, 6.8, "Inverted pendulum", "the gyro gets an offset", ("pole angle, rad", 0.3), CART),
    ("biped", "tilt_bias", 1004, 1.0, 5.6, "Standing biped", "the tilt sensor gets an offset", ("tilt of the trunk, rad", 0.3), BIPED),
    ("biped", "encoder_freeze_and_push", 1010, 1.4, 6.4, "Standing biped", "a joint encoder freezes, later the robot is pushed", ("tilt of the trunk, rad", 0.8), BIPED),
    ("cartpole", "motor_nearly_dead", 1001, 2.4, 6.8, "Inverted pendulum", "the motor loses most of its force: both controllers fail", ("pole angle, rad", 1.0), CART),
]
NAMES = {"baseline": "Conventional controller", "fault_aware": "With diagnosis and recovery"}


def trial(model, scenario, seed, controller):
    out = ROOT / f"runs/film/{model}-{scenario}-{seed}-{controller}.json"
    if not out.exists():
        out.parent.mkdir(parents=True, exist_ok=True)
        subprocess.run([ROOT / "build/runtime-rust/release/resilientbot", "run", model, "--scenario", scenario, "--seed", str(seed), "--controller", controller,
                        "--trace", out, "--root", ROOT], check=True, stdout=subprocess.DEVNULL)
    return json.loads(out.read_text())


class Stage:
    """Draws one robot in the states of a trace."""

    def __init__(self, model, seed, camera):
        self.robot = make(model, seed, 0.002)
        self.robot.m.vis.global_.offwidth, self.robot.m.vis.global_.offheight = VIEW
        self.renderer = mujoco.Renderer(self.robot.m, VIEW[1], VIEW[0])
        self.camera = mujoco.MjvCamera()
        self.camera.distance, self.camera.azimuth, self.camera.elevation = camera[:3]
        self.camera.lookat[:] = camera[3]

    def picture(self, state, push):
        m, d = self.robot.m, self.robot.d
        d.qpos[:], d.qvel[:] = state[: m.nq], state[m.nq :]
        mujoco.mj_forward(m, d)
        self.renderer.update_scene(d, self.camera)
        if push is not None:
            scene, body = self.renderer.scene, "trunk" if "trunk" in [m.body(i).name for i in range(m.nbody)] else "pole"
            tip = d.xpos[m.body(body).id] + [0, 0, 0.25]
            way = np.eye(3)[push[0]] * np.sign(push[1])
            g = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3), np.zeros(9), np.array([*(np.array(FAULT) / 255), 1], np.float32))
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_ARROW, 0.025, tip - way * 0.5, tip - way * 0.12)
            scene.ngeom += 1
        return self.renderer.render()


def colour(c, rgb, alpha=1.0):
    c.set_source_rgba(*(v / 255 for v in rgb), alpha)


def text(c, x, y, s, size=17, rgb=INK, bold=False, align=0.0):
    c.select_font_face("DejaVu Sans", cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD if bold else cairo.FONT_WEIGHT_NORMAL)
    c.set_font_size(size)
    colour(c, rgb)
    c.move_to(x - align * c.text_extents(s)[4], y)
    c.show_text(s)


def picture(c, rgb, x, y):
    h, w = rgb.shape[:2]
    data = np.zeros((h, w, 4), np.uint8)
    data[..., :3] = rgb[..., ::-1]
    c.set_source_surface(cairo.ImageSurface(cairo.FORMAT_RGB24, w, h, bytearray(data.tobytes()), w * 4), x, y)
    c.paint()


def curves(c, box, t, series, now, span, limits, title, marks):
    """Lines up to the present moment."""
    x0, y0, w, h = box
    px = lambda s: x0 + (s - span[0]) / (span[1] - span[0]) * w  # noqa: E731
    py = lambda v: y0 + h - (np.clip(v, *limits) - limits[0]) / (limits[1] - limits[0]) * h  # noqa: E731
    text(c, x0, y0 - 9, title, 13.5, SOFT)
    colour(c, LINE)
    c.set_line_width(1)
    for v in (limits[0], 0, limits[1]):
        c.move_to(x0, py(v))
        c.line_to(x0 + w, py(v))
        c.stroke()
        text(c, x0 - 6, py(v) + 4, f"{v:g}", 11, SOFT, align=1)
    for a, b in marks:
        if now > a:
            colour(c, FAULT, 0.10)
            c.rectangle(px(max(a, span[0])), y0, px(min(b, now)) - px(max(a, span[0])), h)
            c.fill()
    for values, rgb in series:
        keep = np.flatnonzero((t >= span[0]) & (t <= now))
        if len(keep) < 2:
            continue
        colour(c, rgb)
        c.set_line_width(2.2)
        c.move_to(px(t[keep[0]]), py(values[keep[0]]))
        for i in keep[1:]:
            c.line_to(px(t[i]), py(values[i]))
        c.stroke()


def scene_frames(spec, only=None):
    model, scenario, seed, begin, end, title, trouble, (signal, top), camera = spec
    runs = {k: trial(model, scenario, seed, k) for k in NAMES}
    stages = {k: Stage(model, seed, camera) for k in NAMES}
    t = np.array(runs["baseline"]["trace"]["t"])
    faults = []
    ends = [e["t"] for e in runs["baseline"]["report"]["events"] if e["kind"] == "fault_off"]
    starts = [e["t"] for e in runs["baseline"]["report"]["events"] if e["kind"] == "fault_on"]
    for i, f in enumerate(sorted(runs["baseline"]["report"]["faults"], key=lambda f: f["start"]["at"])):
        faults.append((f, starts[i], ends[0] if f["duration"] is not None and ends else np.inf))
    values = {k: np.array(r["trace"]["y"])[:, 0] if model == "joint" else np.array(r["trace"]["tilt"]) for k, r in runs.items()}
    effort = {k: np.array(r["trace"]["u"]) for k, r in runs.items()}
    motor = {"joint": (0, 8, "motor torque, N m"), "cartpole": (0, 15, "motor force, N"), "biped": (3, 40, "torque of the left ankle, N m")}[model]
    frames = np.arange(begin, end, 1 / FPS) if only is None else only
    for now in frames:
        i = int(np.searchsorted(t, now))
        surface = cairo.ImageSurface(cairo.FORMAT_RGB24, W, H)
        c = cairo.Context(surface)
        colour(c, PAPER)
        c.paint()
        text(c, 16, 33, title, 23, bold=True)
        on = now >= starts[0]
        text(c, 24 + c.text_extents(title)[4] + 10, 33, trouble if on else "all is well", 19, FAULT if on else SOFT)
        text(c, W - 16, 33, f"{now:.1f} s", 17, SOFT, align=1)
        for k, x in (("baseline", 16), ("fault_aware", W - 16 - VIEW[0])):
            trace = runs[k]["trace"]
            push = next(((f["index"], f["severity"]) for f, a, b in faults if f["kind"] == "push" and a <= now <= b + 0.15), None)
            picture(c, stages[k].picture(np.array(trace["truth"][i]), push), x, 48)
            text(c, x + 12, 74, NAMES[k], 17, BASE if k == "baseline" else AWARE, bold=True)
            fallen = runs[k]["report"]["failed_at"]
            if fallen is not None and now >= fallen:
                text(c, x + VIEW[0] - 12, 74, "failed", 17, FAULT, bold=True, align=1)
        span, marks = (begin, end), [(a, b) for _, a, b in faults]
        both = [(values["baseline"], BASE), (values["fault_aware"], AWARE)]
        limits = (-top, top) if model != "biped" else (0, top)
        reference = [(np.array(runs["baseline"]["trace"]["reference"]), (200, 206, 212))] if model == "joint" else []
        curves(c, (56, 476, 360, 112), t, reference + both, now, span, limits, signal, marks)
        curves(c, (478, 476, 360, 112), t, [(effort[k][:, motor[0]], rgb) for k, rgb in (("baseline", BASE), ("fault_aware", AWARE))], now, span,
               (-motor[1], motor[1]), motor[2], marks)
        # Probabilities of the causes, as the control engine reports them.
        text(c, 880, 467, "what the control engine believes", 13.5, SOFT)
        causes = {k: v for k, v in runs["fault_aware"]["trace"]["causes"][i].items() if v > 0.02} or {"none": 1.0}
        for row, (name, p) in enumerate(sorted(causes.items(), key=lambda kv: -kv[1])[:4]):
            y = 476 + 28 * row
            colour(c, LINE)
            c.rectangle(985, y + 2, 210, 16)
            c.fill()
            colour(c, (44, 138, 91) if name == "none" else AWARE)
            c.rectangle(985, y + 2, 210 * p, 16)
            c.fill()
            text(c, 976, y + 16, "no fault" if name == "none" else name, 14, align=1)
            text(c, 1204, y + 16, f"{100 * p:.0f} %", 14, SOFT)
        # Time line of the supervisor.
        x0, w, y = 176, W - 16 - 176, 628
        px = lambda s: x0 + np.clip((s - begin) / (end - begin), 0, 1) * w  # noqa: E731,B023
        text(c, 16, y + 14, "supervisor", 14, SOFT)
        text(c, 16, y + 48, "fault", 14, SOFT)
        states = runs["fault_aware"]["trace"]["state"]
        first, last = int(np.searchsorted(t, begin)), i
        start = first
        for j in range(first + 1, last + 2):
            if j > last or states[j] != states[start]:
                colour(c, STATES[states[start]])
                c.rectangle(px(t[start]), y, max(2.0, px(t[min(j, last)]) - px(t[start])), 20)
                c.fill()
                start = j
        for a, b in marks:
            if now > a:
                colour(c, FAULT, 0.8)
                c.rectangle(px(a), y + 36, max(3.0, px(min(b, now)) - px(a)), 14)
                c.fill()
        state = states[i].replace("_", " ")
        if state == "normal" and runs["fault_aware"]["trace"]["causes"][i].get("none", 0) < 0.5:
            state = "normal, the fault is being compensated"
        colour(c, STATES[states[i]])
        c.rectangle(16, 690, 14, 14)
        c.fill()
        text(c, 38, 703, f"supervisor: {state}", 15, bold=True)
        text(c, W - 16, 703, "MuJoCo simulation, no hardware", 13, SOFT, align=1)
        rows = np.frombuffer(surface.get_data(), np.uint8).reshape(H, surface.get_stride() // 4, 4)
        yield rows[:, :W, 2::-1].copy()


def main():
    media = ROOT / "media"
    media.mkdir(exist_ok=True)
    if "--stills" in sys.argv:
        from matplotlib.image import imsave
        for n, spec in enumerate(SCENES):
            for frame in scene_frames(spec, [spec[3] + 0.8 * (spec[4] - spec[3])]):
                imsave(ROOT / f"runs/film/still-{n}.png", frame)
        return
    video = media / "demo.mp4"
    encoder = subprocess.Popen(["ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-c:v", "libx264",
                                "-crf", "21", "-pix_fmt", "yuv420p", "-movflags", "+faststart", video], stdin=subprocess.PIPE)
    for spec in SCENES:
        for frame in scene_frames(spec):
            encoder.stdin.write(frame.tobytes())
        for _ in range(FPS * 3 // 4):
            encoder.stdin.write(frame.tobytes())
    encoder.stdin.close()
    encoder.wait()
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-i", video, "-vf", "fps=12,scale=900:-2:flags=lanczos", "-c:v", "libwebp_anim", "-q:v", "62", "-loop", "0",
                    media / "demo.webp"], check=True)


if __name__ == "__main__":
    main()
