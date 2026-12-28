"""The simulated robots against known physics, and the message loop of the simulation."""

import json

import mujoco
import numpy as np
import pytest
from resilientbot.robots import make
from resilientbot.server import Server


def healthy(n):
    return {"effectiveness": np.ones(n), "limit": np.ones(n), "friction": np.zeros(n), "external": np.zeros(n), "payload": 0.0, "push": [0, 0, 0]}


@pytest.mark.parametrize("name", ["joint", "cartpole", "biped"])
def test_robots_repeat_exactly_and_differ_between_seeds(name):
    def run(seed):
        r = make(name, seed, 0.002)
        for _ in range(50):
            r.step(np.full(r.m.nu, 0.5), healthy(r.m.nu))
        return np.concatenate([*map(np.ravel, r.channels().values()), r.d.qpos])

    assert np.array_equal(run(3), run(3)) and not np.array_equal(run(3), run(4))


def test_a_hanging_link_swings_with_the_period_of_a_pendulum():
    r = make("joint", 1, 0.001)
    r.m.dof_damping[:] = r.m.dof_frictionloss[:] = 0
    r.friction[:] = 0
    r.d.qpos[0] = 0.02
    m, inertia = r.m.body_mass[1], None
    full = np.zeros((1, 1))
    mujoco.mj_forward(r.m, r.d)
    mujoco.mj_fullM(r.m, r.d, full)
    inertia = full[0, 0]
    q = []
    for _ in range(4000):
        r.step(np.zeros(1), healthy(1))
        q.append(r.d.qpos[0])
    crossings = np.flatnonzero(np.diff(np.sign(q)) > 0)
    period = np.diff(crossings).mean() * 0.001
    assert period == pytest.approx(2 * np.pi * np.sqrt(inertia / (m * 9.81 * 0.2)), rel=2e-3)


def test_faults_of_the_plant_have_the_promised_size():
    def torque(u, **change):
        r = make("joint", 1, 0.002)
        r.step(np.array([u]), healthy(1) | {k: np.array([v]) for k, v in change.items()})
        return r.applied[0]

    assert torque(4.0) == 4.0 and torque(4.0, effectiveness=0.25) == 1.0
    assert torque(6.0, limit=0.5) == 4.0 and torque(9.0) == 8.0

    # A payload adds exactly its weight times its arm to the torque that holds the link still.
    def holding(mass):
        r = make("joint", 1, 0.002)
        r.carry(mass)
        r.d.qpos[0] = np.pi / 2
        mujoco.mj_forward(r.m, r.d)
        return r.d.qfrc_bias[0]

    assert holding(1.0) - holding(0.0) == pytest.approx(9.81 * 0.35, rel=1e-3)


def test_the_biped_weighs_what_the_controller_believes_and_falls_without_control():
    r = make("biped", 2, 0.002)
    assert r.m.body_mass.sum() == pytest.approx(27.0, rel=0.05)
    before = r.truth()
    assert before["tilt"] < 0.01 and not r.failed
    for _ in range(1000):
        r.step(np.zeros(10), healthy(10))
    assert r.failed and r.impact > 0.3


def test_the_server_answers_bad_messages_with_errors():
    s = Server()
    plant = {k: (v.tolist() if hasattr(v, "tolist") else v) for k, v in healthy(1).items()}
    configure = {"v": 1, "type": "configure", "model": "joint", "seed": 1, "control_dt": 0.002, "initial": []}
    step = {"v": 1, "type": "step", "seq": 0, "u": [0.0], "plant": plant}

    def kind(message):
        return s.answer(message if isinstance(message, str) else json.dumps(message))["type"]

    assert kind(step) == "error"
    for bad in ("{", "[1]", configure | {"v": 9}, configure | {"model": "car"}, configure | {"control_dt": 0.0015}, {"v": 1, "type": "sing"}):
        assert kind(bad) == "error"
    assert kind(configure) == "ready"
    assert kind(step | {"seq": 5}) == "error" and kind(step | {"u": [0.0, 1.0]}) == "error"
    assert kind(step) == "observation"
    assert s.answer('{"v":1,"type":"shutdown"}') is None
