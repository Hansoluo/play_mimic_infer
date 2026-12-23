"""Ground-anchored goal frame G (C2 task).

Frame G: origin sits above the armbase at the nominal standing height, and follows only the
base horizontal position and yaw, so base pitch/roll/height do not move the goal. The policy
takes the goal in the armbase frame, which does pitch, roll and sink with the body, so the
goal is converted every step (`goal_to_armbase`). On the robot the tilt comes from the IMU
and the base height from the leg angles (`LegKinematics.base_height`); the estimate matches
MuJoCo ground truth but has not been checked against a measurement on the robot.
"""

import numpy as np

# Frame G origin height at the level standing pose (play_supermimic arm_goals.py).
GROUND_ORIGIN_Z = 0.419
HEIGHT_VERIFIED = False

# Trained goal ranges, copied from play_supermimic/tasks/maniploco/arm_goals.py.
C0C = {
    "length": (0.3, 0.6),
    "pitch": (-1.2566, 1.0472),
    "yaw": (-2.3562, 2.3562),
    "box_upper": np.array([0.3, 0.15, -0.115]),
    "box_lower": np.array([-0.2, -0.15, -0.515]),
}
C2_GROUND = {
    "band": {"length": (0.55, 0.88), "pitch": (-0.8378, -0.3840), "yaw": (-0.7854, 0.7854)},
    "floor": 0.04 - GROUND_ORIGIN_Z,
}


def cart_to_sphere(c):
    c = np.asarray(c, dtype=np.float64)
    length = max(float(np.linalg.norm(c)), 1e-6)
    return np.array([length, np.arcsin(np.clip(c[2] / length, -1, 1)), np.arctan2(c[1], c[0])])


def sphere_to_cart(s):
    length, pitch, yaw = s
    return np.array(
        [
            length * np.cos(pitch) * np.cos(yaw),
            length * np.cos(pitch) * np.sin(yaw),
            length * np.sin(pitch),
        ]
    )


def clamp_goal(goal, previous):
    """Nearest goal inside the trained ranges; a step into the body box is refused."""
    length, pitch, yaw = cart_to_sphere(goal)
    band = C2_GROUND["band"]
    pitch, yaw = np.clip(pitch, *C0C["pitch"]), np.clip(yaw, *C0C["yaw"])
    far = pitch <= band["pitch"][1] and abs(yaw) <= band["yaw"][1]
    longest = band["length"][1] if far else C0C["length"][1]
    cart = sphere_to_cart(np.array([np.clip(length, C0C["length"][0], longest), pitch, yaw]))
    cart[2] = max(cart[2], C2_GROUND["floor"])
    inside = np.all(cart < C0C["box_upper"]) and np.all(cart > C0C["box_lower"])
    return np.asarray(previous, dtype=np.float64).copy() if inside else cart


def goal_to_armbase(goal, up_body, base_height, mount):
    """Armbase-frame goal of a frame-G goal, for the measured body tilt and height.

    `up_body` is the world up axis in the base frame (yaw-free). `mount` is the armbase
    origin in the base frame; the armbase axes are the base axes. Same result as
    play_supermimic's ground_world followed by local_goal.
    """
    up = np.asarray(up_body, dtype=np.float64)
    up = up / np.linalg.norm(up)
    left = np.array([0.0, up[2], -up[1]])  # level y axis in the base frame: zero yaw
    left /= np.linalg.norm(left)
    forward = np.cross(left, up)
    level = np.array(
        [mount[0] + goal[0], mount[1] + goal[1], GROUND_ORIGIN_Z + goal[2] - base_height]
    )
    return forward * level[0] + left * level[1] + up * level[2] - np.asarray(mount)


def goal_world_to_armbase(world_goal, base_xy, yaw, mount_xy):
    """armbase-frame goal from a frame-G world goal. Frame G is level, so yaw only."""
    c, s = np.cos(yaw), np.sin(yaw)
    origin = np.array(
        [
            base_xy[0] + c * mount_xy[0] - s * mount_xy[1],
            base_xy[1] + s * mount_xy[0] + c * mount_xy[1],
            GROUND_ORIGIN_Z,
        ]
    )
    return goal_armbase_from_offset(world_goal - origin, yaw)


def goal_armbase_from_offset(delta_world, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array(
        [
            c * delta_world[0] + s * delta_world[1],
            -s * delta_world[0] + c * delta_world[1],
            delta_world[2],
        ]
    )
