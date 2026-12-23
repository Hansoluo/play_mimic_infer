"""MuJoCo mirror: open-loop replay of the same 18-D joint targets the robot receives.

The simulation consumes the targets `Session` sends to the real robot and never feeds an
observation back to the policy. Numerical settings follow play_supermimic's "converged"
profile; gains come from resources/config/motor.yaml (the training motor profile). The
scene is the training repo's go2_airbot_play_flat.xml with its <model> retargeted to the
MJCF beside it.
"""

import threading
import time

import numpy as np

from . import paths
from .contract import DEFAULT_Q, JOINT_NAMES, POLICY_DT

SIM_DT = 0.01
MAX_TARGET_AGE = 0.25  # seconds a target stays valid; damping (no target) pauses the sim
# play_supermimic/configs/backend/mujoco_converged.yaml
SOLVER_ITERATIONS = 50
LINE_SEARCH_ITERATIONS = 50
SOLVER_TOLERANCE = 1e-12
LINE_SEARCH_TOLERANCE = 1e-6


class MujocoSim:
    """Position-PD mirror of the real robot. Load/step run in the sim thread."""

    def __init__(self, scene_xml=None, motor_path=None):
        import mujoco

        self._mj = mujoco
        self.model = mujoco.MjModel.from_xml_path(str(scene_xml or paths.SIM_SCENE))
        self.model.opt.timestep = SIM_DT
        self.model.opt.iterations = SOLVER_ITERATIONS
        self.model.opt.ls_iterations = LINE_SEARCH_ITERATIONS
        self.model.opt.tolerance = SOLVER_TOLERANCE
        self.model.opt.ls_tolerance = LINE_SEARCH_TOLERANCE
        self.data = mujoco.MjData(self.model)
        self.joints = np.array([self.model.joint(n).id for n in JOINT_NAMES])
        self.qids = self.model.jnt_qposadr[self.joints]
        self.vids = self.model.jnt_dofadr[self.joints]
        self.aids = np.array(
            [
                next(a for a in range(self.model.nu) if self.model.actuator_trnid[a, 0] == j)
                for j in self.joints
            ]
        )
        free = [
            j
            for j in range(self.model.njnt)
            if self.model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE
        ]
        if len(free) != 1:
            raise ValueError("scene must have exactly one free joint")
        self.free_qadr = int(self.model.jnt_qposadr[free[0]])
        self._apply_motor(__import__("yaml").safe_load((motor_path or paths.MOTOR).read_text()))
        self.reset_home()

    def _apply_motor(self, motor):
        for key in ("kp", "kd", "passive_damping", "frictionloss", "armature", "torque_limit"):
            if np.shape(motor[key]) != (18,) or not np.isfinite(motor[key]).all():
                raise ValueError(f"Invalid motor profile: {key}")
        if motor.get("gain_precision") != "float32":
            raise ValueError("Source-compatible gains require float32 conversion")
        kp = np.array(motor["kp"], np.float32)
        kd = np.array(motor["kd"], np.float32)
        self.model.actuator_gainprm[self.aids, 0] = kp
        self.model.actuator_biasprm[self.aids, 1] = -kp
        self.model.actuator_biasprm[self.aids, 2] = -kd
        self.model.dof_damping[self.vids] = motor["passive_damping"]
        self.model.dof_frictionloss[self.vids] = motor["frictionloss"]
        self.model.dof_armature[self.vids] = motor["armature"]
        limits = np.array(motor["torque_limit"])
        self.model.actuator_forcerange[self.aids] = np.stack((-limits, limits), -1)
        self.model.actuator_forcelimited[self.aids] = 1

    def reset_home(self):
        self._mj.mj_resetDataKeyframe(self.model, self.data, self.model.key("home").id)
        self.data.qvel[:] = 0
        self.data.ctrl[self.aids] = DEFAULT_Q
        self._mj.mj_forward(self.model, self.data)

    def reset_from(self, q18, quat_wxyz, base_z, base_xy=(0.0, 0.0)):
        """Place the robot at the measured real pose (joints + base) and zero velocities."""
        q18 = np.asarray(q18, dtype=np.float64)
        quat = np.asarray(quat_wxyz, dtype=np.float64)
        if (
            q18.shape != (18,)
            or quat.shape != (4,)
            or not (np.isfinite(q18).all() and np.isfinite(quat).all())
        ):
            raise ValueError("Invalid real pose")
        norm = float(np.linalg.norm(quat))
        if norm < 1e-6:
            raise ValueError("Invalid real pose")
        self.data.qpos[self.free_qadr : self.free_qadr + 3] = (
            float(base_xy[0]),
            float(base_xy[1]),
            float(base_z),
        )
        self.data.qpos[self.free_qadr + 3 : self.free_qadr + 7] = quat / norm
        self.data.qpos[self.qids] = q18
        self.data.qvel[:] = 0
        self.data.ctrl[self.aids] = DEFAULT_Q
        self._mj.mj_forward(self.model, self.data)

    def step(self, target):
        target = np.asarray(target, dtype=np.float64)
        if target.shape != (18,) or not np.isfinite(target).all():
            raise ValueError("Invalid actuation target")
        n = round(POLICY_DT / self.model.opt.timestep)
        if not np.isclose(n * self.model.opt.timestep, POLICY_DT):
            raise ValueError("Non-integral policy decimation")
        self.data.ctrl[self.aids] = target
        for _ in range(n):
            self._mj.mj_step(self.model, self.data)
        self._mj.mj_forward(self.model, self.data)

    def pose(self):
        base_pos = self.data.qpos[self.free_qadr : self.free_qadr + 3].copy()
        base_quat = self.data.qpos[self.free_qadr + 3 : self.free_qadr + 7].copy()
        q = self.data.qpos[self.qids].copy()
        return base_pos, base_quat, q


class SimThread(threading.Thread):
    """50 Hz open-loop stepper. `Session` targets are published into it; damping pauses it."""

    def __init__(self, sim=None):
        super().__init__(name="mujoco-sim", daemon=True)
        self.sim = sim
        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        self._target = None
        self._target_time = 0.0
        self._reset = None
        self.error = ""
        self.steps = 0
        identity = (np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0]), DEFAULT_Q.copy())
        self.pose = (*identity, 0)

    def stop(self):
        self._stop_event.set()

    def set_target(self, target):
        with self._lock:
            self._target = np.asarray(target, dtype=np.float32).copy()
            self._target_time = time.monotonic()

    def request_reset(self, q18, quat_wxyz, base_z):
        with self._lock:
            self._reset = (
                np.asarray(q18, dtype=np.float32).copy(),
                np.asarray(quat_wxyz, dtype=np.float32).copy(),
                float(base_z),
            )

    def run(self):
        try:
            if self.sim is None:
                self.sim = MujocoSim()
        except Exception as exc:  # noqa: BLE001 - the console stays usable without the sim
            self.error = f"mujoco 不可用：{exc}"
            return
        sim = self.sim
        next_at = time.monotonic()
        while not self._stop_event.is_set():
            now = time.monotonic()
            with self._lock:
                reset, self._reset = self._reset, None
                target = self._target if now - self._target_time < MAX_TARGET_AGE else None
            try:
                if reset is not None:
                    sim.reset_from(*reset)
                    self.steps = 1
                if target is not None:
                    sim.step(target)
                    self.steps += 1
                if reset is not None or target is not None:
                    base_pos, base_quat, q = sim.pose()
                    self.pose = (base_pos, base_quat, q, self.steps)
            except Exception as exc:  # noqa: BLE001 - report and stop stepping
                self.error = str(exc)
                return
            next_at += POLICY_DT
            time.sleep(max(0.0, next_at - time.monotonic()))

    def status(self):
        with self._lock:
            active = (
                self._target is not None and time.monotonic() - self._target_time < MAX_TARGET_AGE
            )
        return {
            "ok": not self.error and self.sim is not None,
            "error": self.error,
            "steps": self.steps,
            "active": active,
        }
