"""Shared 50 Hz control session: hardware, teleop, policy step, recording, shutdown.

`run` (terminal keys) and `web` (browser console) both build a Session and drive
`Session.loop(source)`. A source supplies one Teleop intent and lifecycle events per tick;
the loop body, safety gates, deadline timing, recording and shutdown stay the same.
"""

import json
import sys
import threading
import time
from pathlib import Path

import numpy as np

from . import contract, paths, policy
from .arm_servo import AirbotServo
from .control import Controller
from .ground import HEIGHT_VERIFIED, goal_to_armbase
from .kinematics import ArmKinematics, LegKinematics, nominal_hold_target
from .record import McapRecorder
from .robot_io import Go2Legs
from .teleop import Intent, Teleop, intent_from_key, load_controls

MAX_STATE_AGE = 0.05
MAX_TILT_Z = 0.5  # upvector z below this means the body is past ~60 degrees

PHASE_DAMPED = "damped"  # lying / damping; "stand" is accepted
PHASE_RUNNING = "running"  # standing; Teleop.enabled decides whether the policy drives
PHASE_FAULT = "fault"  # latched fault; damping only until "clear_fault"
# After the stand ramp the policy is only enabled once the legs have stayed quiet.
SETTLE_SPEED = 0.15  # rad/s, max leg joint speed
SETTLE_QUIET = 0.5  # seconds below SETTLE_SPEED
SETTLE_MIN = 1.0  # minimum hold time after the ramp
SETTLE_TIMEOUT = 3.0  # give up waiting and stay standing, not enabled


def _key_name(char):
    mapping = {"\r": "ENTER", "\n": "ENTER", " ": "SPACE"}
    return mapping.get(char, char.upper())


class Recorder:
    FIELDS = ("t", "q", "dq", "obs", "action", "target", "velocity", "goal", "enabled", "fault")

    def __init__(self):
        self.data = {key: [] for key in self.FIELDS}

    def add(self, t, snap, result, accepted, fault):
        self.data["t"].append(t)
        self.data["q"].append(snap.q.copy())
        self.data["dq"].append(snap.dq.copy())
        self.data["obs"].append(result.observation.copy() if result else np.zeros(76, np.float32))
        self.data["action"].append(result.raw_action.copy() if result else np.zeros(18, np.float32))
        self.data["target"].append(result.target.copy() if result else np.zeros(18, np.float32))
        self.data["velocity"].append(np.asarray(accepted.velocity, np.float32))
        self.data["goal"].append(np.asarray(accepted.goal, np.float32))
        self.data["enabled"].append(bool(accepted.enabled))
        self.data["fault"].append(fault or "")

    def save(self, out, meta):
        out.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(out / "trace.npz", **{k: np.array(v) for k, v in self.data.items()})
        (out / "meta.json").write_text(json.dumps(meta, indent=1, ensure_ascii=False))
        return out


class JointSampler(threading.Thread):
    """100 Hz joint samples for the MCAP. Reads only; the control loop never waits for it."""

    def __init__(self, legs, arm, record, period=0.01):
        super().__init__(name="sampler", daemon=True)
        self.legs, self.arm, self.record = legs, arm, record
        self.period = period
        # Not `self._stop`: that name is Thread._stop(), and join() calls it.
        self._stop_event = threading.Event()

    def stop(self):
        self._stop_event.set()

    def run(self):
        next_at = time.monotonic()
        while not self._stop_event.is_set():
            q, dq, gyro, quat, stamp = self.legs.sample()
            self.record.add("/legs/state", {"t": stamp, "q": q.tolist(), "dq": dq.tolist()})
            self.record.add("/imu", {"t": stamp, "gyro": gyro.tolist(), "quat": quat.tolist()})
            if self.arm.available:
                self.record.add(
                    "/arm/state",
                    {
                        "t": time.monotonic(),
                        "q": self.arm.positions().tolist(),
                        "dq": self.arm.velocities().tolist(),
                    },
                )
            next_at += self.period
            time.sleep(max(0.0, next_at - time.monotonic()))


def _shutdown(legs, arm, stand, rest, arm_home, lower):
    """Normal exit: arm home, legs back to the start pose, then damping.

    After a fault (stale feedback, tilt, remote stop) the feedback or the posture cannot be
    trusted, so no position ramp is commanded: damping only.
    """
    try:
        if lower:
            print("[arm] 回默认位；[go2] 回到启动姿态", flush=True)
            if arm.available:
                arm.set_target(arm_home)
            until = time.monotonic() + 2.0
            while time.monotonic() < until:
                legs.hold(stand)
                time.sleep(contract.POLICY_DT)
            legs.ramp(rest, 2.0)
        else:
            print("[go2] 阻尼", flush=True)
        for _ in range(25):
            legs.damping()
            time.sleep(contract.POLICY_DT)
    finally:
        arm.release()
    print("Exit", flush=True)
    return 0


class Session:
    """Hardware + policy wiring, one 50 Hz loop body, one recording."""

    def __init__(self, args, log=print):
        self.args = args
        self.log = log
        self.controls = load_controls(paths.CONTROLS)
        motor = __import__("yaml").safe_load(paths.MOTOR.read_text())
        self.manifest = policy.load_manifest(paths.DEFAULT_MANIFEST)
        onnx = policy.OnnxPolicy(paths.DEFAULT_POLICY)
        self.kin = ArmKinematics(paths.URDF)
        self.leg_kin = LegKinematics(paths.URDF)
        self.hold = nominal_hold_target(self.kin, motor["kp"][12:], motor["torque_limit"][12:])
        self.control = Controller(
            onnx,
            self.kin,
            self.hold,
            self.manifest["control"]["leg_scale"],
            self.manifest["control"]["arm_scale"],
        )
        self.teleop = Teleop(self.controls)
        self.context = contract.ControlContext()
        self.stand = contract.DEFAULT_Q[:12].copy()  # the policy's nominal stance
        self.arm = None
        self.legs = None
        self.rest = None
        self.recorder = None
        self.record = None
        self.sampler = None
        self.out = None
        self.phase = PHASE_DAMPED
        self.fault = None
        self.started = time.monotonic()
        self.observers = []  # callables receiving the 18-D target sent to the robot
        self.arm_target = contract.DEFAULT_Q[12:].copy()
        self.last_target = None
        self.last_target_time = 0.0
        self.last_height = 0.3

    # ---- setup -------------------------------------------------------------------------
    def open(self):
        """Connect arm and legs, release the motion service, start recording. None = ok."""
        args = self.args
        arm = self.arm = AirbotServo(
            can_port=args.can, gripper=float(self.controls["gripper"]), mode=args.arm_mode
        )
        if args.legs_only:
            arm.reason = "legs-only mode"
            self.log(
                "[arm] --legs-only：不连接机械臂。装了臂时必须去掉此项，\n"
                "      否则臂不受控、观测里的臂姿态是标称值，腿会乱"
            )
        elif not arm.connect():
            # Fail closed: a mounted arm that is limp changes the dynamics the policy was
            # trained on, and the observation would carry a nominal pose that is not measured.
            print(
                f"错误：机械臂不可用（{arm.reason}）。\n"
                "  装了臂：检查 can0、供电后重试，不要加 --legs-only。\n"
                "  没装臂：确认后加 --legs-only 再运行。",
                file=sys.stderr,
            )
            return 4

        legs = self.legs = Go2Legs(args.net, kp=args.kp, kd=args.kd)
        if not legs.wait_ready(10.0):
            print("错误：收不到 rt/lowstate，检查网卡与机器人内部网", file=sys.stderr)
            arm.release()
            return 2
        self.log("[go2] lowstate ok")

        try:
            released = legs.release_motion_service()
        except RuntimeError as exc:
            print(f"错误：{exc}", file=sys.stderr)
            arm.release()
            return 2
        self.log("[go2] 已趴稳并释放运动服务" if released else "[go2] 运动服务未在运行")
        damp_until = time.monotonic() + 0.5
        while time.monotonic() < damp_until:
            legs.damping()
            time.sleep(0.02)
        # Lying pose measured after the motion service let go; the robot returns here on exit.
        self.rest = legs.leg_positions()

        self.recorder = Recorder()
        out = (
            Path(args.record)
            if args.record
            else (Path.home() / "play_mimic_infer_logs" / time.strftime("%Y%m%dT%H%M%S"))
        )
        self.out = out
        record = self.record = McapRecorder(out / "run.mcap")
        if record.start():
            self.log(f"[run] MCAP 录制 {out / 'run.mcap'}")
        else:
            self.log(f"[run] {record.reason}")
        self.sampler = JointSampler(legs, arm, record)
        self.sampler.start()
        self.started = time.monotonic()
        return None

    # ---- observations for the console / simulator -------------------------------------
    def add_observer(self, callback):
        """Call `callback(target18)` for every 18-D target sent to the robot."""
        self.observers.append(callback)

    def _publish(self, target):
        self.last_target = np.asarray(target, dtype=np.float32)
        self.last_target_time = time.monotonic()
        for callback in list(self.observers):
            try:
                callback(self.last_target)
            except Exception as exc:  # noqa: BLE001 - a broken observer must not stop control
                self.log(f"[observe] {exc}")

    def _publish_legs(self, legs_target):
        self._publish(np.r_[np.asarray(legs_target, np.float32), self.arm_target])

    def arm_measured(self):
        return self.arm.positions() if self.arm.available else contract.DEFAULT_Q[12:]

    def real_pose(self):
        """Latest (q18, quat wxyz, up_body, base_height) from the robot feedback."""
        arm_q = self.arm.positions() if self.arm.available else contract.DEFAULT_Q[12:]
        snap = self.legs.snapshot(arm_q, self.arm.velocities(), time.monotonic())
        quat = self.legs.sample()[3]
        height = self.leg_kin.base_height(snap.q[:12], snap.up_body)
        return snap.q, quat, snap.up_body, height

    def status(self):
        state = {
            "phase": self.phase,
            "enabled": bool(self.teleop.enabled),
            "fault": self.fault or "",
            "velocity": [float(v) for v in self.teleop.velocity],
            "goal": [float(v) for v in self.teleop.effective],
            "arm_available": bool(self.arm.available),
            "arm_reason": self.arm.reason,
            "can": self.args.can,
            "record": str(self.out) if self.out else "",
            "height": float(self.last_height),
        }
        if self.arm.available:
            state["tcp"] = [float(v) for v in self.kin.tcp(self.arm.positions())]
        else:
            state["tcp"] = None
        return state

    # ---- transitions -------------------------------------------------------------------
    def _stand(self, settle=False):
        self.log("[go2] 站立：2 s 斜坡到站立位")
        self.arm_target = np.asarray(self.arm_measured(), np.float32).copy()
        self.legs.ramp(self.stand, 2.0, on_target=self._publish_legs)
        self.arm.hold_here()
        if not settle:
            return True
        self.log("[go2] 等待站立稳定后使能模型控制")
        start = time.monotonic()
        calm_since = None
        while time.monotonic() - start < SETTLE_TIMEOUT:
            self.legs.hold(self.stand)
            self._publish(np.r_[self.stand, self.arm_target])
            if self.legs.safety_stop:
                return False
            now = time.monotonic()
            if self.legs.leg_speed() < SETTLE_SPEED:
                calm_since = now if calm_since is None else calm_since
                if now - start >= SETTLE_MIN and now - calm_since >= SETTLE_QUIET:
                    return True
            else:
                calm_since = None
            time.sleep(contract.POLICY_DT)
        self.log("[go2] 站立未稳定，保持未使能")
        return False

    def _lower(self):
        """Safe stow: arm home, hold the stance 2 s, ramp back to rest, then damping."""
        self.log("[arm] 回默认位；[go2] 回到启动姿态")
        if self.arm.available:
            self.arm.set_target(self.hold)
        self.arm_target = np.asarray(self.hold, np.float32).copy()
        until = time.monotonic() + 2.0
        while time.monotonic() < until:
            self.legs.hold(self.stand)
            self._publish(np.r_[self.stand, self.arm_target])
            time.sleep(contract.POLICY_DT)
        self.legs.ramp(self.rest, 2.0, on_target=self._publish_legs)
        for _ in range(25):
            self.legs.damping()
            time.sleep(contract.POLICY_DT)

    # ---- the loop ----------------------------------------------------------------------
    def loop(self, source):
        """Run until quit/fault. Returns (fault, lower)."""
        legs = self.legs
        last = time.monotonic()
        self.started = time.monotonic()
        while True:
            now = time.monotonic()
            intent, events = source.poll(now, self.phase)
            if "quit" in events:
                return None, self.phase == PHASE_RUNNING
            if "interrupt" in events:
                return "interrupted", False
            if self.phase == PHASE_DAMPED:
                if "start" in events or "stand" in events:
                    settled = self._stand(settle="start" in events)
                    self.phase = PHASE_RUNNING
                    if "start" in events and settled:
                        self.teleop.restart()
                        self.teleop.enabled = True
                    last = time.monotonic()
                    continue
                legs.damping()
                time.sleep(max(0.0, now + contract.POLICY_DT - time.monotonic()))
                continue
            if self.phase == PHASE_FAULT:
                legs.damping()
                if "clear_fault" in events:
                    self.fault = None
                    self.teleop.restart()
                    self.context = contract.ControlContext()
                    self.phase = PHASE_DAMPED
                time.sleep(max(0.0, now + contract.POLICY_DT - time.monotonic()))
                continue
            # running (standing; enabled or not)
            if "down" in events:
                self._lower()
                self.teleop.restart()
                self.context = contract.ControlContext()
                self.phase = PHASE_DAMPED
                last = time.monotonic()
                continue
            if "estop" in events:
                self.fault = "estop"
                self.record.event("fault", fault="estop")
                if not source.can_reset:
                    return "estop", False
                self.phase = PHASE_FAULT
                continue
            if "start" in events and not self.teleop.enabled:
                intent = Intent(intent.chassis, intent.tcp, intent.events | {"enable"})
            deadline = last + contract.POLICY_DT
            fault = self._step(now, deadline, intent)
            if fault is not None:
                self.fault = fault
                self.record.event("fault", fault=fault)
                if not source.can_reset:
                    return fault, False
                self.phase = PHASE_FAULT
                continue
            if self.args.duration and now - self.started > self.args.duration:
                return None, True
            last = deadline
            time.sleep(max(0.0, deadline - time.monotonic()))

    def _step(self, now, deadline, intent):
        """One 20 ms tick of the original run loop. Returns a fault string or None."""
        legs, arm, args = self.legs, self.arm, self.args
        if legs.safety_stop:
            return "remote_select_stop"
        age = now - legs.source_time()
        if age > MAX_STATE_AGE:
            return f"stale_feedback {age * 1000:.0f}ms"
        if not args.legs_only and not arm.available:
            return f"arm_lost: {arm.reason}"

        accepted = self.teleop.step(intent)
        # With --legs-only the arm is not measured; the nominal pose stands in.
        arm_q = arm.positions() if arm.available else contract.DEFAULT_Q[12:]
        arm_dq = arm.velocities()
        snap = legs.snapshot(arm_q, arm_dq, time.monotonic())
        if not snap.valid:
            return "invalid_feedback"
        if snap.upvector[2] < MAX_TILT_Z:
            return f"tilt {snap.upvector[2]:.2f}"

        result = None
        # The operator's goal is in the level frame G; the policy takes it in the armbase
        # frame, which tilts and sinks with the body.
        height = self.leg_kin.base_height(snap.q[:12], snap.up_body)
        self.last_height = float(height)
        goal = goal_to_armbase(accepted.goal, snap.up_body, height, self.kin.mount_pos)
        if accepted.enabled:
            result = self.control.step(
                snap,
                contract.TaskCommand(accepted.velocity, goal),
                self.context,
                hold_arm=accepted.hold,
            )
            legs.hold(result.target[:12], repeat=1)
            if arm.available:
                arm.set_target(result.target[12:])
            self.arm_target = result.target[12:].copy()
            self.context = result.next_context
            self._publish(result.target)
        else:
            legs.hold(self.stand, repeat=1)
            self._publish(np.r_[self.stand, self.arm_target])
        wrote = time.monotonic()
        self.recorder.add(now - self.started, snap, result, accepted, None)
        self.record.add(
            "/policy",
            {
                "t": now,
                "obs": (result.observation if result else np.zeros(76)).tolist(),
                "action": (result.raw_action if result else np.zeros(18)).tolist(),
                "target": (result.target if result else np.zeros(18)).tolist(),
                "velocity": np.asarray(accepted.velocity).tolist(),
                "goal": np.asarray(accepted.goal).tolist(),
                "goal_armbase": goal.tolist(),
                "base_height": height,
                # Step start and LowState arrival to the leg command: the loop's
                # own share of the feedback delay.
                "write_ms": (wrote - now) * 1000.0,
                "latency_ms": (wrote - float(snap.source_times[0])) * 1000.0,
                "enabled": bool(accepted.enabled),
            },
        )
        legs_target = result.target[:12] if result else self.stand
        self.record.add(
            "/legs/command",
            {"t": now, "q": legs_target.tolist(), "kp": legs.kp, "kd": legs.kd},
        )
        if result is not None and arm.available:
            self.record.add(
                "/arm/command",
                {
                    "t": now,
                    "pos": result.target[12:].tolist(),
                    "vel": [0.0] * 6,
                    "kp": list(arm.KP),
                    "kd": list(arm.KD),
                },
            )
        # Second write of the 100 Hz pair. The recording above runs inside the 10 ms
        # gap; sleeping the gap first left the step no margin and it ran at 23 ms.
        resend = wrote + 0.01
        if resend < deadline - 0.002:
            time.sleep(max(0.0, resend - time.monotonic()))
            legs.hold(legs_target, repeat=1)
        return None

    # ---- teardown ----------------------------------------------------------------------
    def close(self, fault, lower):
        """Stop the sampler, write the recording, shut the robot down. Returns exit code."""
        self.sampler.stop()
        self.sampler.join(timeout=1.0)
        self.record.event("fault", fault=fault or "")
        self.record.close()
        args = self.args
        manifest = self.manifest
        meta = {
            "policy": {
                "run_id": manifest["run_id"],
                "snapshot": manifest["snapshot"],
                "onnx_sha256": manifest["onnx_sha256"],
                "status": manifest.get("status"),
                "deployment_approved": manifest.get("deployment_approved"),
            },
            "arm": {
                "available": bool(self.arm.available),
                "reason": self.arm.reason,
                "can": args.can,
            },
            "net": args.net,
            "kp": args.kp,
            "kd": args.kd,
            "policy_dt": contract.POLICY_DT,
            "ground_height_verified": HEIGHT_VERIFIED,
            "fault": fault,
            "limitations": [
                "base height is estimated from the leg angles, not measured",
                "chassis keys latch until the opposite key or Space",
            ],
        }
        saved = self.recorder.save(self.out, meta)
        self.log(
            json.dumps(
                {"recorded": str(saved), "fault": fault, "steps": len(self.recorder.data["t"])},
                ensure_ascii=False,
            )
        )
        return _shutdown(
            self.legs,
            self.arm,
            self.stand,
            self.rest,
            self.hold,
            lower=(fault is None and lower),
        )


def drive(session, source):
    """Run a session with `source` to completion and shut down. Returns exit code."""
    fault = None
    lower = False
    try:
        fault, lower = session.loop(source)
    except KeyboardInterrupt:
        # Ctrl-C or SIGTERM mid-gait: the posture is unknown, so damping only.
        fault = "interrupted"
        print("\n[run] Ctrl-C / stop", flush=True)
    session.close(fault, lower)
    return 0 if fault is None else 3


class TerminalSource:
    """Terminal keys as a command source: the original `run` key handling."""

    can_reset = False

    def __init__(self, term, controls, record, log=print):
        self.term = term
        self.controls = controls
        self.record = record
        self.log = log
        self.announced = False
        self.held, self.held_until = None, 0.0

    def poll(self, now, phase):
        events = set()
        char = self.term.read()
        if char is not None:
            name = _key_name(char)
            if phase == PHASE_DAMPED:
                if name == "Q":
                    events.add("quit")
                elif name == "ENTER":
                    events.add("stand")
            else:
                self.record.event("key", name=name)
                if name == "Q":
                    events.add("quit")
                else:
                    self.held = name
                    self.held_until = time.monotonic() + float(self.controls["key_hold_s"])
        if phase == PHASE_RUNNING and not self.announced:
            self.announced = True
            self.log(
                "[run] 已站立，策略未使能。Enter 使能，Space 停止行走，X 停用，Q 退出；"
                "W/S 前后、A/D 转向（按一次保持，反向键换向），"
                "I/K/J/L/U/O 移动末端，G 回位。"
            )
        active = self.held if now <= self.held_until else None
        intent = intent_from_key(active) if active else intent_from_key("NONE")
        if active in ("ENTER", "SPACE", "X", "R", "G"):
            intent = intent_from_key(active, pressed=True)
        return intent, events
