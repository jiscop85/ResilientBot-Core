"""The three simulated robots: physics, imperfect sensors, and faults of the plant.

Every trial draws a robot that differs a little from the nominal data the controller uses: masses, friction and
sensor errors. Without this, a residual between model and robot would be zero by construction.
"""

from pathlib import Path

import mujoco
import numpy as np

MODELS = Path(__file__).resolve().parents[2] / "models"
ENCODER_STEP = 2 * np.pi / 2**14


class Robot:
    """A MuJoCo model with one motor per controlled joint."""

    file = ""
    spread = {"mass": 0.05, "friction": 0.25, "damping": 0.25}

    def __init__(self, seed, control_dt, initial=()):
        self.rng = np.random.default_rng([seed, 77])
        self.m = mujoco.MjModel.from_xml_path(str(MODELS / self.file))
        self.d = mujoco.MjData(self.m)
        self.substeps = round(control_dt / self.m.opt.timestep)
        if abs(self.substeps * self.m.opt.timestep - control_dt) > 1e-9 or self.substeps < 1:
            raise ValueError(f"control_dt {control_dt} is not a multiple of the physics step {self.m.opt.timestep}")
        self.joints = self.m.actuator_trnid[:, 0]
        self.dofs = self.m.jnt_dofadr[self.joints]
        self.qadr = self.m.jnt_qposadr[self.joints]
        self.limits = self.m.actuator_ctrlrange[:, 1].copy()
        self.payload = self.m.body("payload").id
        self.perturb()
        self.friction = self.m.dof_frictionloss.copy()
        self.scratch = mujoco.MjData(self.m)
        self.carried = 0.0
        self.applied = np.zeros(self.m.nu)
        self.impact = 0.0
        self.failed = False
        self.reset(initial)
        mujoco.mj_forward(self.m, self.d)

    def perturb(self):
        """The real robot is never exactly the one on paper."""
        r, s = self.rng, self.spread
        scale = 1 + s["mass"] * r.uniform(-1, 1, self.m.nbody)
        self.m.body_mass[:] *= scale
        self.m.body_inertia[:] *= scale[:, None]
        self.m.dof_frictionloss[:] *= 1 + s["friction"] * r.uniform(-1, 1, self.m.nv)
        self.m.dof_damping[:] *= 1 + s["damping"] * r.uniform(-1, 1, self.m.nv)
        mujoco.mj_setConst(self.m, mujoco.MjData(self.m))

    def reset(self, initial):
        for i, x in enumerate(initial):
            (self.d.qpos if i < self.m.nq else self.d.qvel)[i % self.m.nq] = x

    def carry(self, mass):
        if mass != self.carried:
            self.m.body_mass[self.payload] = 1e-6 + mass
            self.m.body_inertia[self.payload] = 1e-9 + 0.4 * mass * 0.04**2
            mujoco.mj_setConst(self.m, self.scratch)
            self.carried = mass

    def step(self, u, plant):
        m, d = self.m, self.d
        limit = self.limits * plant["limit"]
        # The current loop follows the command up to what the drive can give; a weak motor turns it into less torque.
        self.current = np.clip(u, -limit, limit)
        self.applied = self.current * plant["effectiveness"]
        d.ctrl[:] = self.applied
        d.qfrc_applied[self.dofs] = plant["external"]
        m.dof_frictionloss[self.dofs] = self.friction[self.dofs] + plant["friction"]
        self.carry(plant["payload"])
        self.push(np.array(plant["push"]))
        for _ in range(self.substeps):
            mujoco.mj_step(m, d)
        self.watch()

    def push(self, force):
        pass

    def watch(self):
        pass

    def encoder(self, q, noise):
        return np.round((q + self.rng.normal(0, noise, np.shape(q))) / ENCODER_STEP) * ENCODER_STEP


class Joint(Robot):
    file = "joint.xml"

    def __init__(self, *args):
        super().__init__(*args)
        self.offset = self.rng.normal(0, 5e-4, 2)

    def channels(self):
        q = self.d.qpos[0]
        return {"q_link": [self.encoder(q, 5e-4) + self.offset[0]], "q_motor": [self.encoder(q, 5e-4) + self.offset[1]],
                "torque": [getattr(self, "current", np.zeros(1))[0] + self.rng.normal(0, 0.03)]}

    def watch(self):
        self.failed |= abs(self.d.qpos[0]) > 2.6 or abs(self.d.qvel[0]) > 25

    def truth(self):
        return {"y": [self.d.qpos[0], self.d.qvel[0]], "tilt": 0.0}


class CartPole(Robot):
    file = "cartpole.xml"

    def __init__(self, *args):
        super().__init__(*args)
        self.offset = np.array([self.rng.normal(0, 5e-4), self.rng.normal(0, 1e-3), self.rng.normal(0, 3e-3)])

    def push(self, force):
        self.d.xfrc_applied[self.m.body("pole").id, :3] = force

    def channels(self):
        d, r = self.d, self.rng
        return {"x": [d.qpos[0] + r.normal(0, 5e-4) + self.offset[0]], "theta": [self.encoder(d.qpos[1], 5e-4) + self.offset[1]],
                "gyro": [d.qvel[1] + r.normal(0, 0.01) + self.offset[2]],
                "torque": [getattr(self, "current", np.zeros(1))[0] + r.normal(0, 0.05)]}

    def watch(self):
        self.failed |= abs(self.d.qpos[1]) > 1.0 or abs(self.d.qpos[0]) > 1.4

    def truth(self):
        return {"y": [self.d.qpos[0], self.d.qpos[1]], "tilt": self.d.qpos[1]}


class Biped(Robot):
    file = "biped.xml"

    def __init__(self, *args):
        super().__init__(*args)
        r, n = self.rng, len(self.joints)
        self.m.geom_friction[self.m.geom("ground").id, 0] = r.uniform(0.6, 1.0)
        self.offset = r.normal(0, 1e-3, (2, n))
        self.tilt_offset = r.normal(0, 2e-3, 2)
        self.trunk = self.m.body("trunk").id
        self.soles = [self.m.geom("left_sole").id, self.m.geom("right_sole").id]
        self.home = None

    def reset(self, initial):
        from_table = [0.0, -0.225, 0.45, -0.225, 0.0]
        self.d.qpos[self.qadr] = from_table * 2
        for i, x in enumerate(initial):   # start speed of the trunk, for stability studies
            self.d.qvel[i] = x
        mujoco.mj_forward(self.m, self.d)
        lowest = min(self.d.geom_xpos[self.m.geom(s).id][2] for s in ("left_sole", "right_sole"))
        self.d.qpos[2] -= lowest - 0.0148

    def push(self, force):
        self.d.xfrc_applied[self.trunk, :3] = force
        self.d.xfrc_applied[self.trunk, 3:] = np.cross([0, 0, 0.1], force)   # at the height of the chest

    def rotation(self):
        return self.d.xmat[self.trunk].reshape(3, 3)

    def tilt(self):
        """Roll and pitch of the trunk, from the direction of gravity."""
        g = self.rotation().T @ [0, 0, 1]
        return np.array([np.arctan2(g[1], g[2]), np.arctan2(-g[0], np.hypot(g[1], g[2]))])

    def channels(self):
        d, r, n = self.d, self.rng, len(self.joints)
        q = d.qpos[self.qadr]
        tau = self.applied + r.normal(0, 0.3, n)   # strain gauges behind the gears
        return {"q_link": list(self.encoder(q, 5e-4) + self.offset[0]), "q_motor": list(self.encoder(q, 5e-4) + self.offset[1]),
                "torque": list(tau), "tilt": list(self.tilt() + self.tilt_offset + r.normal(0, 1e-3, 2)),
                "gyro": list(d.qvel[3:6] + r.normal(0, 0.01, 3))}

    def com(self):
        feet = np.mean([self.d.geom_xpos[s] for s in self.soles], 0)
        return self.d.subtree_com[self.trunk] - feet

    def watch(self):
        upright = self.rotation()[2, 2]
        height = self.d.xpos[self.trunk][2]
        if not self.failed and (upright < np.cos(0.8) or height < 0.42):
            self.failed = True
        for c in self.d.contact[: self.d.ncon]:
            hit = {c.geom1, c.geom2} - set(self.soles)
            if len(hit) == 2 and self.impact == 0.0:   # the ground and something that is not a sole
                body = self.m.geom_bodyid[max(hit)]
                speed = np.zeros(6)
                mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_BODY, body, speed, 0)
                self.impact = float(np.linalg.norm(speed[3:]))

    def truth(self):
        c = self.com()
        if self.home is None:
            self.home = c[:2].copy()
        return {"y": list(c[:2] - self.home), "tilt": float(np.arccos(np.clip(self.rotation()[2, 2], -1, 1)))}


ROBOTS = {"joint": Joint, "cartpole": CartPole, "biped": Biped}


def make(name, seed, control_dt, initial=()):
    if name not in ROBOTS:
        raise ValueError(f"no model {name}")
    return ROBOTS[name](seed, control_dt, initial)
