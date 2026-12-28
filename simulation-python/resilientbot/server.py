"""The simulation process: reads one JSON message per line and answers each with one. See protocol/PROTOCOL.md."""

import json
import sys

import numpy as np

from .robots import make

VERSION = 1


class Server:
    def __init__(self):
        self.robot = None

    def configure(self, msg):
        dt = float(msg["control_dt"])
        self.robot = make(msg["model"], int(msg["seed"]), dt, msg.get("initial", ()))
        self.dt, self.next = dt, 0
        return {"type": "ready", "v": VERSION, "actuators": self.robot.m.nu, "limits": self.robot.limits.tolist()}

    def step(self, msg):
        r = self.robot
        if r is None:
            raise ValueError("configure first")
        if msg["seq"] != self.next:
            raise ValueError(f"step {msg['seq']} instead of {self.next}")
        u = np.array(msg["u"], float)
        if u.shape != (r.m.nu,) or not np.isfinite(u).all():
            raise ValueError("a command needs one finite number per actuator")
        # The first message only asks for the start state: no command has been computed yet.
        if self.next > 0:
            r.step(u, msg["plant"])
        self.next += 1
        truth = r.truth() | {"failed": bool(r.failed), "u": r.applied.tolist(), "impact": r.impact,
                             "state": [*r.d.qpos.tolist(), *r.d.qvel.tolist()]}
        return {"type": "observation", "v": VERSION, "seq": msg["seq"], "t": round(msg["seq"] * self.dt, 9),
                "channels": {k: [float(x) for x in v] for k, v in r.channels().items()}, "truth": truth}

    def answer(self, line):
        """One reply per message; an error message for everything that cannot be done."""
        try:
            msg = json.loads(line)
            if msg.get("v") != VERSION:
                raise ValueError(f"protocol {msg.get('v')} instead of {VERSION}")
            if msg["type"] == "shutdown":
                return None
            return {"configure": self.configure, "step": self.step}[msg["type"]](msg)
        except (KeyError, TypeError, ValueError, AttributeError) as e:
            return {"type": "error", "v": VERSION, "message": f"{type(e).__name__}: {e}"}


def main():
    server = Server()
    for line in sys.stdin:
        reply = server.answer(line)
        if reply is None:
            break
        sys.stdout.write(json.dumps(reply, separators=(",", ":"), default=float) + "\n")
        sys.stdout.flush()


if __name__ == "__main__":
    main()
