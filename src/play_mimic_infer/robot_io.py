"""Go2 leg I/O over unitree_sdk2py, plus a state machine and safety gate.

Leg joint order is policy order (FL, FR, RL, RR), mapped to Unitree motor indices here.
No command is written unless the caller asks for one; `read_only()` exists so `check`
can inspect feedback without ever publishing to `rt/lowcmd`.
"""

import struct
import threading
import time

import numpy as np

from .contract import StateSnapshot

# Policy order -> Unitree LowState/LowCmd motor index (FL, FR, RL, RR).
LEG_IDS = np.array([3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8])


class KeyMap:
    start = 2
    select = 3
    A = 8
    B = 9
    X = 10
    Y = 11
    up = 12
    right = 13
    down = 14
    left = 15


class RemoteController:
    """Decodes wireless_remote, kept only to read the safety stop button."""

    def __init__(self):
        self.button = [0] * 16

    def set(self, data):
        keys = struct.unpack("H", data[2:4])[0]
        for i in range(16):
            self.button[i] = (keys & (1 << i)) >> i


class Go2Legs:
    def __init__(self, net, kp=60.0, kd=2.0, joint_ids=LEG_IDS):
        from unitree_sdk2py.core.channel import (
            ChannelFactoryInitialize,
            ChannelPublisher,
            ChannelSubscriber,
        )
        from unitree_sdk2py.idl.default import (
            unitree_go_msg_dds__LowCmd_,
            unitree_go_msg_dds__LowState_,
        )
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowCmd_ as LowCmdGo
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_ as LowStateGo
        from unitree_sdk2py.utils.crc import CRC

        self._now = time.monotonic
        self._lock = threading.Lock()
        self._crc = CRC()
        self._kp, self._kd = float(kp), float(kd)
        self._ids = np.asarray(joint_ids)
        self._cmd = unitree_go_msg_dds__LowCmd_()
        self._state = unitree_go_msg_dds__LowState_()
        self._received = np.zeros(3)
        self._remote = RemoteController()
        self._stamp = 0.0
        self._ready = False

        ChannelFactoryInitialize(0, net)
        self._cmd.head[0] = 0xFE
        self._cmd.head[1] = 0xEF
        self._cmd.level_flag = 0xFF
        for i in range(20):
            self._cmd.motor_cmd[i].mode = 0x01
            self._cmd.motor_cmd[i].q = 2.146e9
            self._cmd.motor_cmd[i].dq = 16000.0
        self._publisher = ChannelPublisher("rt/lowcmd", LowCmdGo)
        self._publisher.Init()
        self._subscriber = ChannelSubscriber("rt/lowstate", LowStateGo)
        self._subscriber.Init(self._on_state, 10)

    def _on_state(self, msg):
        now = self._now()
        with self._lock:
            self._state = msg
            self._remote.set(msg.wireless_remote)
            self._stamp = now
            self._received[:] = now
            self._ready = msg.tick != 0

    @property
    def kp(self):
        return self._kp

    @property
    def kd(self):
        return self._kd

    @property
    def ready(self):
        with self._lock:
            return self._ready

    @property
    def safety_stop(self):
        with self._lock:
            return self._remote.button[KeyMap.select] == 1

    def wait_ready(self, timeout=10.0):
        deadline = self._now() + timeout
        while self._now() < deadline:
            if self.ready:
                return True
            time.sleep(0.02)
        return False

    def source_time(self):
        with self._lock:
            return float(self._stamp)

    def snapshot(self, arm_q, arm_dq, arm_stamp):
        with self._lock:
            state = self._state
            received = self._received.copy()
            q = np.array([state.motor_state[i].q for i in self._ids], dtype=np.float32)
            dq = np.array([state.motor_state[i].dq for i in self._ids], dtype=np.float32)
            gyro = np.array(state.imu_state.gyroscope, dtype=np.float32)
            quat = np.array(state.imu_state.quaternion, dtype=np.float32)
            stamp = float(self._stamp)
            valid = bool(self._ready)
        from scipy.spatial.transform import Rotation

        rotation = Rotation.from_quat(quat[[1, 2, 3, 0]]).as_matrix() if valid else np.eye(3)
        return StateSnapshot(
            gyro,
            rotation[:, 2].astype(np.float32),
            np.r_[q, np.asarray(arm_q, dtype=np.float32)].astype(np.float32),
            np.r_[dq, np.asarray(arm_dq, dtype=np.float32)].astype(np.float32),
            np.array([stamp, arm_stamp, stamp]),
            received,
            valid,
            rotation[2].copy(),
        )

    # ---- writes -----------------------------------------------------------------------
    def _write(self, legs, kp, kd):
        for idx, motor in enumerate(self._ids):
            cmd = self._cmd.motor_cmd[int(motor)]
            cmd.q = float(legs[idx])
            cmd.dq = 0.0
            cmd.kp = float(kp)
            cmd.kd = float(kd)
            cmd.tau = 0.0
        self._cmd.crc = self._crc.Crc(self._cmd)
        self._publisher.Write(self._cmd)

    def damping(self, kd=8.0):
        for motor in range(20):
            self._cmd.motor_cmd[motor].q = 0.0
            self._cmd.motor_cmd[motor].dq = 0.0
            self._cmd.motor_cmd[motor].kp = 0.0
            self._cmd.motor_cmd[motor].kd = kd
        self._cmd.crc = self._crc.Crc(self._cmd)
        self._publisher.Write(self._cmd)

    def ramp(self, target, duration, stop=None, on_target=None):
        """Interpolate the current measured pose to `target` with KP/KD active."""
        target = np.asarray(target, dtype=np.float32)
        if target.shape != (12,):
            raise ValueError("Leg target must have 12 entries")
        with self._lock:
            start = np.array([self._state.motor_state[i].q for i in self._ids], dtype=np.float32)
        steps = max(1, int(duration / 0.01))
        for step in range(1, steps + 1):
            if stop is not None and stop():
                return False
            alpha = step / steps
            command = start * (1 - alpha) + target * alpha
            self._write(command, self._kp, self._kd)
            if on_target is not None:
                on_target(command)
            time.sleep(0.01)
        return True

    def hold(self, legs, repeat=2, period=0.01):
        """Send one leg target at 1/period. Two writes per 20 ms policy step keep the
        low-level loop at 100 Hz, as go2_play_infer did with ctrl_dt = 0.01."""
        target = np.asarray(legs, dtype=np.float32)
        for index in range(repeat):
            self._write(target, self._kp, self._kd)
            if index + 1 < repeat:
                time.sleep(period)

    def release_motion_service(self):
        """Stop the Unitree motion service so low-level commands are accepted."""
        from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import (
            MotionSwitcherClient,
        )
        from unitree_sdk2py.go2.sport.sport_client import SportClient

        sport = SportClient()
        sport.SetTimeout(5.0)
        sport.Init()
        switcher = MotionSwitcherClient()
        switcher.SetTimeout(5.0)
        switcher.Init()
        return self._release(sport, switcher)

    def _release(self, sport, switcher):
        """Lie down under the motion service, wait until still, then release it.

        StandDown returns when the request is accepted, not when the robot is down, and
        ReleaseMode cuts motor power at once. Releasing before the legs are still drops the
        robot, so a robot that does not settle is left with the motion service in charge.
        """
        released = False
        _, result = switcher.CheckMode()
        while result.get("name"):
            sport.StandDown()
            if not self.wait_still():
                raise RuntimeError("StandDown 后腿未停稳，未释放运动服务")
            switcher.ReleaseMode()
            released = True
            time.sleep(1.0)
            _, result = switcher.CheckMode()
        return released

    def wait_still(self, timeout=6.0, quiet=0.5, minimum=1.0, threshold=0.15):
        """True once every leg joint has stayed below `threshold` rad/s for `quiet` s."""
        start = self._now()
        calm_since = None
        while self._now() - start < timeout:
            with self._lock:
                speed = max(abs(self._state.motor_state[int(i)].dq) for i in self._ids)
            now = self._now()
            if speed >= threshold:
                calm_since = None
            else:
                calm_since = now if calm_since is None else calm_since
                if now - start >= minimum and now - calm_since >= quiet:
                    return True
            time.sleep(0.02)
        return False

    def leg_positions(self):
        """Measured leg joint angles in policy order."""
        with self._lock:
            return np.array([self._state.motor_state[i].q for i in self._ids], dtype=np.float32)

    def leg_speed(self):
        """Largest absolute leg joint velocity in rad/s, read from rt/lowstate."""
        with self._lock:
            state = self._state
            return max(abs(state.motor_state[int(i)].dq) for i in self._ids)

    def battery(self):
        """BMS state of charge in percent from rt/lowstate, or None if unavailable."""
        with self._lock:
            state = self._state
        try:
            soc = int(state.bms_state.soc)
        except Exception:  # noqa: BLE001 - optional field on the message
            return None
        return soc if 0 <= soc <= 100 else None

    def sample(self):
        """q, dq, gyro and quaternion with the receive time, for the 100 Hz recorder."""
        with self._lock:
            state = self._state
            stamp = float(self._stamp)
            return (
                np.array([state.motor_state[i].q for i in self._ids], dtype=np.float32),
                np.array([state.motor_state[i].dq for i in self._ids], dtype=np.float32),
                np.array(state.imu_state.gyroscope, dtype=np.float32),
                np.array(state.imu_state.quaternion, dtype=np.float32),
                stamp,
            )
