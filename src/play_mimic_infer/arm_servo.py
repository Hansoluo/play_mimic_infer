"""Airbot Play arm at 100 Hz through airbot_hardware_py MIT control.

Adapted from airbot_vr_py/src/airbot_vr/robot/{servo_thin.py,arm_control.py,lpf.py}
(servo_thin `Arm.run`, AirbotPlayThin, OnlineVariableStepLPF). The 50 Hz control loop only
pushes joint targets; this thread samples the filter every tick and writes MIT, which is what
makes the motion smooth without the arm SDK server.

Two modes. `pvt` is the driver's own position loop and the default: it is the mode dev12 ran
with, before MIT was tried. `mit` sends the trained joint PD (Kp [95,115,100,52,54,55],
Kd [3.5,3.8,2.5,1.5,1.5,1.5]) the way go2_play_infer did through arm_sdk. dev13 ran MIT and
the held-goal oscillation grew, so MIT stays behind `--arm-mode mit` until the calibration
in docs/html/2026-12-02-real-wbc-bow-plan.html measures the gains that do not oscillate.

The arm is optional: with no CAN interface, no power, or no airbot_hardware_py the servo
reports unavailable and the robot runs with the arm held at its measured pose.
"""

import math
import threading
import time

import numpy as np


class OnlineVariableStepLPF:
    """Exact-dt 3-pole low-pass plus velocity/acceleration limiter (airbot_vr_py/lpf.py)."""

    def __init__(self, fc, kp=math.nan, kd=0.0, v_max=math.inf, a_max=math.inf):
        self.RC = 1.0 / (2.0 * math.pi * fc)
        self.y1 = self.y2 = self.y3 = 0.0
        self.x_prev = 0.0
        self.t_lpf = 0.0
        self.y = 0.0
        self.v = 0.0
        self.t_lim = 0.0
        self.kp, self.kd, self.v_max, self.a_max = kp, kd, v_max, a_max
        self.y_target_prev = 0.0
        self.t_target_prev = 0.0
        self.initialized = False

    def reset(self, value):
        self.y1 = self.y2 = self.y3 = value
        self.x_prev = value
        self.y = value
        self.v = 0.0
        self.y_target_prev = value
        self.t_lpf = self.t_lim = self.t_target_prev = time.time()
        self.initialized = True

    def update(self, t, x):
        if not self.initialized:
            self.reset(x)
            return
        dt = t - self.t_lpf
        if dt > 0:
            self._step_lpf(dt)
            self.t_lpf = t
        self.x_prev = x

    def sample(self, t):
        dt_lpf = t - self.t_lpf
        if dt_lpf > 0:
            self._step_lpf(dt_lpf)
            self.t_lpf = t
        y_target = self.y3
        dt_tgt = t - self.t_target_prev
        v_target = (y_target - self.y_target_prev) / dt_tgt if dt_tgt > 0 else 0.0
        self.y_target_prev, self.t_target_prev = y_target, t
        dt_lim = t - self.t_lim
        if dt_lim > 0:
            err = y_target - self.y
            kp_eff = (1.0 / dt_lim) if math.isnan(self.kp) else self.kp
            v_des = kp_eff * err + self.kd * (v_target - self.v)
            dv_max = self.a_max * dt_lim
            self.v += max(min(v_des - self.v, dv_max), -dv_max)
            self.v = max(min(self.v, self.v_max), -self.v_max)
            self.y += self.v * dt_lim
            self.t_lim = t
        return self.y

    def _step_lpf(self, dt):
        alpha = math.exp(-dt / self.RC)
        self.y1 = alpha * self.y1 + (1.0 - alpha) * self.x_prev
        self.y2 = alpha * self.y2 + (1.0 - alpha) * self.y1
        self.y3 = alpha * self.y3 + (1.0 - alpha) * self.y2


class ArmUnavailable(RuntimeError):
    pass


class AirbotServo:
    """Owns the CAN device; never enables motors unless `connect()` succeeds."""

    MAX_WRITE_FAILURES = 20
    # Trained joint-space PD (play_supermimic/configs/motor/go2_airbot_play_unilab_v1.yaml).
    KP = (95.0, 115.0, 100.0, 52.0, 54.0, 55.0)
    KD = (3.5, 3.8, 2.5, 1.5, 1.5, 1.5)
    EFF = (0.0,) * 6

    def __init__(self, can_port="can0", gripper=0.07, hz=100, mode="pvt"):
        # 100 Hz: the library's comm object treats a still-pending write as "abort", and a
        # 1 Mbit/s bus carries 7 MIT frames plus the arm's own telemetry comfortably at
        # 100 Hz. The 100 Hz low-pass keeps the motion smooth at 50 Hz policy targets.
        self.can_port = can_port
        self.gripper = float(gripper)
        self.mode = mode
        self.period = 1.0 / hz
        self.available = False
        self.reason = ""
        self._arm = None
        self._lpfs = [
            OnlineVariableStepLPF(fc=100, kp=10, kd=0.2, v_max=5000, a_max=100) for _ in range(6)
        ]
        self._running = threading.Event()
        self._executor = None
        self._thread = None
        self._last = np.zeros(6, dtype=np.float32)

    # ---- lifecycle -------------------------------------------------------------------
    def connect(self):
        try:
            import airbot_hardware_py as ah
        except Exception as exc:  # noqa: BLE001 - any import failure means no arm
            self.reason = f"airbot_hardware_py unavailable: {exc}"
            return False
        try:
            self._arm = ah.Play.create(
                ah.MotorType.OD,
                ah.MotorType.OD,
                ah.MotorType.OD,
                ah.MotorType.DM,
                ah.MotorType.DM,
                ah.MotorType.DM,
                ah.EEFType.NA,
                ah.MotorType.NA,
            )
            # The executor owns the io threads that complete every CAN write. It must outlive
            # connect(): as a local it was destroyed on return, no write ever completed, and
            # the library logged "write operation already in progress" for each frame.
            self._executor = ah.create_asio_executor(4)
            executor = self._executor
            if not self._arm.init(executor.get_io_context(), self.can_port, 250):
                raise ArmUnavailable(f"Play.init failed on {self.can_port}")
            control_mode = (
                ah.MotorControlMode.MIT if self.mode == "mit" else ah.MotorControlMode.PVT
            )
            self._arm.set_param("arm.control_mode", control_mode)
            self._arm.enable()
            self._eef = None
            try:
                self._eef = ah.EEF1.create(ah.EEFType.G2, ah.MotorType.DM)
                self._eef.init(executor.get_io_context(), self.can_port, 250)
                self._eef.enable()
                self._eef.set_param("control_mode", ah.ParamValue(ah.ParamType.UINT32_LE, 4))
                self._eef_cmd = ah.EEFCommand1()
                self._eef_cmd.pos = [self.gripper]
                self._eef_cmd.vel = [10.0]
                self._eef_cmd.current_threshold = [5.0]
            except Exception:  # noqa: BLE001 - gripper is optional
                self._eef = None
        except Exception as exc:  # noqa: BLE001
            self.reason = f"arm init failed: {exc}"
            self._arm = None
            return False
        if not self._probe_writes():
            self.reason = f"CAN 写入失败：{self.can_port} 上的臂没有接受 MIT 指令"
            self._safe_release()
            return False
        self.available = True
        self.reason = ""
        for lpf, value in zip(self._lpfs, self._arm.state().pos):
            lpf.reset(float(value))
        self._running.set()
        self._thread = threading.Thread(target=self._loop, name="arm-servo", daemon=True)
        self._thread.start()
        return True

    def _write(self, pos, vel=None):
        """One MIT frame: the trained Kp/Kd plus the filtered position and velocity feed-forward.

        The MIT law is tau = Kp(pos_cmd - pos) + Kd(vel_cmd - vel) + eff. `vel` is the filtered
        target's own velocity, so a moving target does not fight the damping term.
        """
        if self.mode == "mit":
            if vel is None:
                vel = [0.0] * 6
            return self._arm.mit(list(pos), list(vel), list(self.EFF), list(self.KP), list(self.KD))
        return self._arm.pvt(list(pos), [math.pi] * 6, [8.0] * 6)

    def _probe_writes(self, attempts=5, period=0.02):
        """Command the current pose a few times; targets equal the measured pose."""
        accepted = 0
        for _ in range(attempts):
            try:
                pos = list(self._arm.state().pos)
                if self._write(pos):
                    accepted += 1
            except Exception as exc:  # noqa: BLE001 - the probe reports failure
                self.reason = f"probe write: {exc}"
            time.sleep(period)
        return accepted >= 3

    def _safe_release(self):
        if self._arm is not None:
            try:
                self._arm.disable()
                self._arm.uninit()
            except Exception as exc:  # noqa: BLE001
                self.reason = f"arm release: {exc}"

    def _loop(self):
        failures = 0
        while self._running.is_set():
            try:
                now = time.time()
                pos, vel = [], []
                for lpf in self._lpfs:
                    pos.append(lpf.sample(now))
                    vel.append(lpf.v)  # filtered target velocity, feeds the MIT damping term
                self._last = np.asarray(pos, dtype=np.float32)
                written = self._write(pos, vel)
                if getattr(self, "_eef", None) is not None:
                    self._eef.pvt(self._eef_cmd)
            except Exception as exc:  # noqa: BLE001 - a dead CAN must not spin
                self.reason = f"arm loop stopped: {exc}"
                self.available = False
                break
            if written is False:
                failures += 1
                if failures >= self.MAX_WRITE_FAILURES:
                    self.reason = f"CAN 写入连续失败 {failures} 次"
                    self.available = False
                    break
            else:
                failures = 0
            time.sleep(self.period)

    def positions(self):
        """Measured joint angles; zeros when the arm is unavailable (position unknown)."""
        if not self.available:
            return np.zeros(6, dtype=np.float32)
        return np.asarray(self._arm.state().pos, dtype=np.float32)

    def velocities(self):
        if not self.available:
            return np.zeros(6, dtype=np.float32)
        return np.asarray(self._arm.state().vel, dtype=np.float32)

    def set_target(self, joints):
        now = time.time()
        for lpf, value in zip(self._lpfs, np.asarray(joints, dtype=np.float64)):
            lpf.update(now, float(value))

    def hold_here(self):
        self.set_target(self.positions())

    def release(self):
        self._running.clear()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        self._safe_release()
        self._executor = None  # after disable/uninit, which still need the io threads
        self.available = False
