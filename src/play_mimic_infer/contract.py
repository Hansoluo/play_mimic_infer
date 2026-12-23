"""Frozen UniLab 76/18 contract shared with play_supermimic.

Copied from play_supermimic/contracts/go2arm.py. Indices are zero-based, half-open.
The deployed ONNX must match this layout exactly; never reorder or renormalize.
"""

from dataclasses import dataclass, field

import numpy as np

CONTRACT = "unilab_go2arm_obs76_act18_v1"
JOINT_NAMES = tuple(
    f"{leg}_{j}_joint" for leg in ("FL", "FR", "RL", "RR") for j in ("hip", "thigh", "calf")
) + tuple(f"joint{i}" for i in range(1, 7))
DEFAULT_Q = np.array(
    [0.1, 0.8, -1.5, -0.1, 0.8, -1.5, 0.1, 0.8, -1.5, -0.1, 0.8, -1.5, 0, 0, 0, 1.6, 0, -1.6],
    dtype=np.float32,
)
LOW = np.array(
    [-0.9472, -1.4, -2.6227] * 4 + [-3.1416, -2.9671, -0.087266, -3.0107, -1.7628, -3.0107],
    dtype=np.float32,
)
HIGH = np.array(
    [0.9472, 2.5, -0.84776] * 4 + [2.0944, 0.17453, 3.1416, 3.0107, 1.7628, 3.0107],
    dtype=np.float32,
)
OBS_FIELDS = {
    "gyro": [0, 3],
    "gravity": [3, 6],
    "base_command": [6, 9],
    "phase": [9, 13],
    "q_minus_default": [13, 31],
    "dq": [31, 49],
    "tcp": [49, 52],
    "goal": [52, 55],
    "tcp_minus_goal": [55, 58],
    "previous_raw_action": [58, 76],
}
POLICY_DT = 0.02
# Standing pose is DEFAULT_Q[:12]: the policy's nominal stance. The lying pose is not a
# constant here; run.py records the measured leg pose at start and returns to it on exit.


def finite(value, shape):
    value = np.asarray(value)
    if value.shape != shape or not np.isfinite(value).all():
        raise ValueError(f"Expected finite {shape}, got {value.shape}")
    return value


def normalize_command(value):
    c = np.clip(finite(value, (3,)), [-0.6, -0.4, -0.8], [1, 0.4, 0.8]).astype(np.float32)
    return c if np.any(np.abs(c) > 0.1) else np.zeros(3, dtype=np.float32)


@dataclass
class StateSnapshot:
    gyro: np.ndarray
    upvector: np.ndarray
    q: np.ndarray
    dq: np.ndarray
    source_times: np.ndarray  # leg, arm, IMU; one monotonic clock domain, seconds
    received_times: np.ndarray
    valid: bool = True
    # World up axis in the base frame, yaw-free. `upvector` is the base z axis in the world
    # frame, as the policy was trained; the goal conversion needs this one. Robot only.
    up_body: np.ndarray = None


@dataclass
class TaskCommand:
    velocity: np.ndarray
    tcp: np.ndarray
    frame: str = "armbase"
    expires: float = float("inf")


@dataclass
class ControlContext:
    phase: float = 0.0
    previous_action: np.ndarray = field(default_factory=lambda: np.zeros(18, np.float32))


@dataclass
class ActuationCommand:
    target: np.ndarray
    raw_action: np.ndarray
    observation: np.ndarray
    arm_delta: np.ndarray
    next_context: ControlContext
    unclipped_target: np.ndarray
