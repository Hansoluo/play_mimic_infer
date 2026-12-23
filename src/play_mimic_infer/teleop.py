"""Operator command layer: pure computation, no terminal, clock or SDK.

Keys follow play_supermimic/configs/evaluation/controls.yaml: W / S forward / backward,
A / D yaw left / right, I / K goal x + / -, J / L goal y + / -, U / O goal z + / -, Enter
enable, Space stop walking, X disable (keeps the goal), G goal home, R reset context (only
while disabled).

A terminal has no key-release event, so chassis keys latch: one press walks until the
opposite key or Space. A short impulse is what the policy sees as a start/stop cycle, and
each of those nets a few centimetres backward before the gait engages; the trained regime
is continuous walking. Latching keeps every walk long enough to go forward, and is
idempotent, so terminal key repeat does nothing.
"""

from dataclasses import dataclass, field

import numpy as np

from .contract import POLICY_DT
from .ground import clamp_goal

CHASSIS_KEYS = {"W": (0, 1), "S": (0, -1), "A": (1, 1), "D": (1, -1)}
TCP_KEYS = {"I": (0, 1), "K": (0, -1), "J": (1, 1), "L": (1, -1), "U": (2, 1), "O": (2, -1)}
EVENT_KEYS = {"ENTER": "enable", "SPACE": "stop", "X": "disable", "R": "reset", "G": "home"}
KEYS = (*CHASSIS_KEYS, *TCP_KEYS, *EVENT_KEYS)


@dataclass(frozen=True)
class Intent:
    chassis: tuple = (0, 0)
    tcp: tuple = (0, 0, 0)
    events: frozenset = field(default_factory=frozenset)


@dataclass(frozen=True)
class Accepted:
    velocity: np.ndarray
    goal: np.ndarray
    hold: bool
    enabled: bool
    reset: bool = False


def intent_from_key(key, pressed=False):
    """One key state from the terminal: held direction keys are single keys by design."""
    chassis, tcp = [0, 0], [0, 0, 0]
    key = key.upper()
    if key in CHASSIS_KEYS:
        axis, sign = CHASSIS_KEYS[key]
        chassis[axis] = sign
    elif key in TCP_KEYS:
        axis, sign = TCP_KEYS[key]
        tcp[axis] = sign
    events = frozenset([EVENT_KEYS[key]]) if pressed and key in EVENT_KEYS else frozenset()
    return Intent(tuple(chassis), tuple(tcp), events)


def load_controls(path):
    import yaml

    config = yaml.safe_load(path.read_text())
    for key in (
        "forward_speed",
        "backward_speed",
        "yaw_speed",
        "linear_accel",
        "yaw_accel",
        "tcp_speed",
        "tcp_slew",
        "walk_settle_steps",
        "home",
        "gripper",
    ):
        if key not in config:
            raise ValueError(f"controls.yaml is missing {key!r}")
    return config


class Teleop:
    def __init__(self, config):
        self.config = config
        self.home = np.asarray(config["home"], dtype=np.float64)
        self.restart()

    def restart(self):
        self.enabled = False
        self.velocity = np.zeros(3)
        self.latched = [0.0, 0.0]  # [fore/aft, yaw]; survives until Space or the opposite key
        self.goal = self.home.copy()
        self.effective = self.home.copy()
        self.settled = int(self.config["walk_settle_steps"])

    def step(self, intent):
        cfg, events = self.config, intent.events
        if "enable" in events:
            self.enabled = True
        if "stop" in events:
            self.latched = [0.0, 0.0]
        if "disable" in events:
            self.enabled = False
            self.latched = [0.0, 0.0]
        reset = False
        if not self.enabled and "reset" in events:
            reset = True
            self.restart()
        if self.enabled and any(intent.chassis):
            axis = 0 if intent.chassis[0] else 1
            self.latched[axis] = float(intent.chassis[axis])
        chassis = tuple(self.latched) if self.enabled else (0, 0)
        wants_walk = any(chassis)
        if "home" in events:
            self.goal = self.home.copy()
        if wants_walk or np.any(self.velocity):
            self.goal = self.home.copy()  # retract, then hold the arm while the base moves
        elif self.enabled and any(intent.tcp):
            delta = np.asarray(intent.tcp, np.float64) * cfg["tcp_speed"] * POLICY_DT
            self.goal = clamp_goal(self.goal + delta, self.goal)
        offset = self.goal - self.effective
        distance, reach = np.linalg.norm(offset), cfg["tcp_slew"] * POLICY_DT
        self.effective = (
            self.goal.copy() if distance <= reach else self.effective + offset / distance * reach
        )
        at_home = np.array_equal(self.effective, self.home)
        self.settled = self.settled + 1 if at_home else 0
        released = wants_walk and self.settled >= cfg["walk_settle_steps"]
        forward = cfg["forward_speed"] if chassis[0] > 0 else cfg["backward_speed"]
        target = (
            np.array([chassis[0] * forward, 0.0, chassis[1] * cfg["yaw_speed"]])
            if released
            else np.zeros(3)
        )
        limit = np.array([cfg["linear_accel"], cfg["linear_accel"], cfg["yaw_accel"]]) * POLICY_DT
        self.velocity = self.velocity + np.clip(target - self.velocity, -limit, limit)
        hold = released or bool(np.any(self.velocity))
        return Accepted(
            self.velocity.astype(np.float32), self.effective.copy(), hold, self.enabled, reset
        )
