"""Portable URDF chain for the Airbot Play arm. Endpoint includes the training site offset.

Copied from play_supermimic/control/kinematics.py. Only forward kinematics and the
nominal gravity hold are needed on the robot: the policy outputs arm joint increments
directly, so no inverse kinematics runs on the NX.
"""

import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from .paths import URDF


class ArmKinematics:
    def __init__(self, path=URDF):
        root = ET.parse(path).getroot()
        joints = {j.get("name"): j for j in root.findall("joint")}
        links = {link.get("name"): link for link in root.findall("link")}
        self.inertials = []
        self.chain = []
        for i in range(1, 7):
            j = joints[f"joint{i}"]
            origin = j.find("origin")
            self.chain.append(
                (
                    np.fromstring(origin.get("xyz"), sep=" "),
                    Rotation.from_euler(
                        "xyz", np.fromstring(origin.get("rpy"), sep=" ")
                    ).as_matrix(),
                    np.fromstring(j.find("axis").get("xyz"), sep=" "),
                )
            )
            inertial = links[j.find("child").get("link")].find("inertial")
            self.inertials.append(
                (
                    float(inertial.find("mass").get("value")),
                    np.fromstring(inertial.find("origin").get("xyz"), sep=" "),
                )
            )
        origin = joints["arm_base_fixed"].find("origin")
        self.mount_pos = np.fromstring(origin.get("xyz"), sep=" ")
        self.mount_rotation = Rotation.from_euler(
            "xyz", np.fromstring(origin.get("rpy"), sep=" ")
        ).as_matrix()
        self.endpoint_pos = np.array([0, 0, 0.015])
        self.endpoint_rotation = Rotation.from_euler("xyz", [0, -1.5708, 0]).as_matrix()

    def evaluate(self, q):
        from .contract import finite

        q = finite(q, (6,))
        p, r, origins, axes = np.zeros(3), np.eye(3), [], []
        for angle, (offset, fixed_r, axis) in zip(q, self.chain):
            p, r = p + r @ offset, r @ fixed_r
            origins.append(p.copy())
            axes.append(r @ axis)
            r = r @ Rotation.from_rotvec(angle * axis).as_matrix()
        p, r = p + r @ self.endpoint_pos, r @ self.endpoint_rotation
        return p, r, origins, axes

    def tcp(self, q):
        return self.evaluate(q)[0]

    def gravity_torque(self, q, gravity_base=(0.0, 0.0, -9.81)):
        """Static arm generalized gravity load from URDF COM Jacobians, Nm."""
        p, r, origins, axes = np.zeros(3), np.eye(3), [], []
        load = np.zeros(6)
        gravity = self.mount_rotation.T @ gravity_base
        for i, (angle, link, inertial) in enumerate(zip(q, self.chain, self.inertials)):
            offset, fixed_r, axis = link
            p, r = p + r @ offset, r @ fixed_r
            origins.append(p.copy())
            axes.append(r @ axis)
            r = r @ Rotation.from_rotvec(angle * axis).as_matrix()
            mass, center = inertial
            com = p + r @ center
            for j in range(i + 1):
                load[j] -= np.cross(axes[j], com - origins[j]) @ (mass * gravity)
        return load


FOOT_CENTER = np.array([-0.002, 0.0, -0.213])  # foot sphere in the calf link
FOOT_RADIUS = 0.022


class LegKinematics:
    """Foot positions in the base frame, and from them the base height above the floor."""

    def __init__(self, path=URDF):
        joints = {j.get("name"): j for j in ET.parse(path).getroot().findall("joint")}
        chains = [
            [joints[f"{leg}_{name}_joint"] for name in ("hip", "thigh", "calf")]
            for leg in ("FL", "FR", "RL", "RR")
        ]

        def read(tag):  # joint x leg x 3
            return np.array(
                [
                    [np.fromstring(c[j].find(tag).get("xyz"), sep=" ") for c in chains]
                    for j in range(3)
                ]
            )

        self.offsets = read("origin")
        x, y, z = np.moveaxis(read("axis"), -1, 0)
        zero = np.zeros_like(x)
        # Rodrigues: R = I + sin(a) K + (1 - cos(a)) K^2. Plain numpy on four legs at once:
        # this runs inside the 50 Hz step, ahead of the leg command.
        self.skew = np.moveaxis(
            np.array([[zero, -z, y], [z, zero, -x], [-y, x, zero]]), (0, 1), (2, 3)
        )
        self.skew2 = self.skew @ self.skew

    def feet(self, q):
        """Foot sphere centres, 4 x 3, for the 12 leg angles in policy order."""
        angles = np.asarray(q, dtype=np.float64).reshape(4, 3).T
        sin, cos = np.sin(angles)[..., None, None], np.cos(angles)[..., None, None]
        rotations = np.eye(3) + sin * self.skew + (1.0 - cos) * self.skew2
        p, r = np.zeros((4, 3)), np.eye(3)
        for offset, rotation in zip(self.offsets, rotations):
            p = p + (r @ offset[..., None])[..., 0]
            r = r @ rotation
        return p + r @ FOOT_CENTER

    def base_height(self, q, up_body):
        """Base origin above the floor. The two lowest feet carry the body, standing or
        trotting, so their mean is the floor."""
        below = np.sort(self.feet(q) @ np.asarray(up_body, dtype=np.float64))[:2]
        return float(FOOT_RADIUS - below.mean())


def nominal_hold_target(kinematics, kp, torque_limit):
    """C0a static arm holder: DEFAULT_Q[12:] + g(q0)/Kp, checked against limits."""
    from .contract import DEFAULT_Q, HIGH, LOW

    gravity = kinematics.gravity_torque(DEFAULT_Q[12:])
    if np.any(np.abs(gravity) >= np.asarray(torque_limit)):
        raise ValueError("Nominal arm gravity exceeds active torque limits")
    target = DEFAULT_Q[12:] + gravity / np.asarray(kp, dtype=np.float64)
    if np.any(target < LOW[12:]) or np.any(target > HIGH[12:]):
        raise ValueError("Gravity-compensated arm holder exceeds target limits")
    return target.astype(np.float32)
