"""Unit tests for the pure layers. No SDK, no simulator, no hardware."""

import json
from pathlib import Path

import numpy as np
import pytest

from play_mimic_infer import contract, paths, policy
from play_mimic_infer.control import Controller, observation
from play_mimic_infer.ground import (
    GROUND_ORIGIN_Z,
    clamp_goal,
    goal_armbase_from_offset,
    goal_to_armbase,
)
from play_mimic_infer.kinematics import ArmKinematics, LegKinematics, nominal_hold_target
from play_mimic_infer.teleop import Teleop, intent_from_key, load_controls


def state(q=None, gyro=None, up=None):
    return contract.StateSnapshot(
        gyro if gyro is not None else np.zeros(3, np.float32),
        up if up is not None else np.array([0.0, 0.0, 1.0], np.float32),
        q if q is not None else contract.DEFAULT_Q.copy(),
        np.zeros(18, np.float32),
        np.zeros(3),
        np.zeros(3),
    )


def test_observation_layout_and_gravity_sign():
    q = contract.DEFAULT_Q.copy()
    obs = observation(
        state(q=q),
        contract.TaskCommand(np.zeros(3), np.array([0.25, 0, 0.25])),
        contract.ControlContext(),
        np.zeros(3),
    )
    assert obs.shape == (76,)
    assert obs.dtype == np.float32
    # gravity field is -upvector; level body -> z = -1
    assert obs[3:6][2] == pytest.approx(-1.0)
    # q - default is zero at the default pose
    assert np.allclose(obs[13:31], 0)


def test_observation_phase_only_when_walking():
    ctx = contract.ControlContext(phase=0.25)
    cmd = contract.TaskCommand(np.array([0.6, 0.0, 0.0]), np.array([0.25, 0, 0.25]))
    walking = observation(state(), cmd, ctx, np.zeros(3))
    assert walking[9:13].tolist() == [0.25, 0.75, 0.75, 0.25]
    still = observation(state(), contract.TaskCommand(np.zeros(3), cmd.tcp), ctx, np.zeros(3))
    assert still[9:13].tolist() == [0.0, 0.0, 0.0, 0.0]


class FakePolicy:
    def __init__(self, action):
        self.action = np.asarray(action, np.float32)

    def __call__(self, obs):
        assert obs.shape == (76,)
        return self.action


def test_controller_mapping_and_hold():
    kin = ArmKinematics()
    hold = nominal_hold_target(kin, [95, 115, 100, 52, 54, 55], [24, 24, 24, 8, 8, 8])
    action = np.zeros(18, np.float32)
    action[:12] = 0.4
    action[12:] = 0.5
    ctrl = Controller(FakePolicy(action), kin, hold, leg_scale=0.25, arm_scale=0.2)
    snap = state()
    cmd = contract.TaskCommand(np.zeros(3), np.array([0.25, 0, 0.25]))

    walk = ctrl.step(snap, cmd, contract.ControlContext(), hold_arm=True)
    assert np.allclose(walk.target[12:], hold)
    assert np.allclose(walk.target[:12], contract.DEFAULT_Q[:12] + 0.25 * 0.4)

    reach = ctrl.step(snap, cmd, contract.ControlContext(), hold_arm=False)
    assert np.allclose(reach.target[12:], snap.q[12:] + 0.2 * 0.5)
    assert np.all(reach.target >= contract.LOW) and np.all(reach.target <= contract.HIGH)


def test_goal_clamp_respects_trained_box_and_floor():
    previous = np.array([0.25, 0.0, 0.25])
    inside_body = clamp_goal(np.array([0.2, -0.1, -0.3]), previous)
    assert np.allclose(inside_body, previous)
    too_far = clamp_goal(np.array([2.0, 0.0, 0.0]), previous)
    assert np.linalg.norm(too_far) <= 0.88 + 1e-6
    below_floor = clamp_goal(np.array([0.6, 0.0, -0.9]), previous)
    assert below_floor[2] >= 0.04 - GROUND_ORIGIN_Z - 1e-9


def test_goal_rotation_uses_yaw_only():
    delta = np.array([1.0, 0.0, 0.0])
    assert np.allclose(goal_armbase_from_offset(delta, 0.0), delta)
    rotated = goal_armbase_from_offset(delta, np.pi / 2)
    assert rotated[0] == pytest.approx(0.0, abs=1e-9)
    assert rotated[1] == pytest.approx(-1.0)


def test_goal_to_armbase_matches_the_training_conversion():
    """ground_world then local_goal of play_supermimic, for any yaw, tilt and height."""
    from scipy.spatial.transform import Rotation

    mount = ArmKinematics().mount_pos
    rng = np.random.default_rng(0)
    for _ in range(20):
        yaw, pitch, roll = rng.uniform([-3, -0.4, -0.4], [3, 0.4, 0.4])
        rotation = Rotation.from_euler("ZYX", [yaw, pitch, roll]).as_matrix()
        base = np.array([*rng.uniform(-2, 2, 2), rng.uniform(0.2, 0.35)])
        goal = rng.uniform([0.3, -0.2, -0.3], [0.7, 0.2, 0.3])
        c, s = np.cos(yaw), np.sin(yaw)
        x, y = mount[0] + goal[0], mount[1] + goal[1]
        world = np.array(
            [base[0] + c * x - s * y, base[1] + s * x + c * y, GROUND_ORIGIN_Z + goal[2]]
        )
        expected = rotation.T @ (world - (base + rotation @ mount))
        assert np.allclose(goal_to_armbase(goal, rotation[2], base[2], mount), expected)


def test_goal_to_armbase_keeps_the_goal_above_the_floor_when_the_body_bows():
    mount = ArmKinematics().mount_pos
    goal = np.array([0.7, -0.1, -0.29])  # 0.129 m above the floor
    level = goal_to_armbase(goal, (0, 0, 1), GROUND_ORIGIN_Z - mount[2], mount)
    assert np.allclose(level, goal)
    pitch = np.radians(13)  # nose down, base 6 cm lower
    up_body = (-np.sin(pitch), 0.0, np.cos(pitch))
    height = GROUND_ORIGIN_Z - mount[2] - 0.06
    bowed = goal_to_armbase(goal, up_body, height, mount)
    assert height + np.dot(up_body, bowed + mount) == pytest.approx(0.129, abs=1e-9)
    # Fed unconverted, the policy would chase a point about 22 cm lower: under the floor.
    assert bowed[2] - goal[2] == pytest.approx(0.22, abs=0.01)


def test_base_height_from_leg_angles():
    legs = LegKinematics()
    standing = legs.base_height(contract.DEFAULT_Q[:12], (0, 0, 1))
    assert standing + ArmKinematics().mount_pos[2] == pytest.approx(GROUND_ORIGIN_Z, abs=0.002)
    crouched = contract.DEFAULT_Q[:12].copy()
    crouched[1::3] += 0.2
    crouched[2::3] -= 0.4
    assert legs.base_height(crouched, (0, 0, 1)) < standing - 0.03
    # Trot: one diagonal pair lifted does not change the height.
    lifted = contract.DEFAULT_Q[:12].copy()
    lifted[[2, 11]] -= 0.5
    assert legs.base_height(lifted, (0, 0, 1)) == pytest.approx(standing, abs=1e-6)


def test_teleop_retracts_before_walking_and_holds():
    controls = load_controls(paths.CONTROLS)
    teleop = Teleop(controls)
    assert not teleop.step(intent_from_key("W")).enabled
    teleop.step(intent_from_key("ENTER", pressed=True))
    first = teleop.step(intent_from_key("W"))
    # The arm is held and the goal retracts to home before the base accelerates.
    assert first.enabled and first.hold
    assert np.allclose(first.goal, controls["home"])
    assert abs(float(first.velocity[0])) < 0.05
    for _ in range(int(controls["walk_settle_steps"])):
        accepted = teleop.step(intent_from_key("W"))
    assert accepted.velocity[0] > 0.0
    assert np.allclose(accepted.goal, controls["home"])
    # Latching: a released key does not stop the walk (it keeps ramping); Space does.
    still_walking = teleop.step(intent_from_key("NONE"))
    assert still_walking.velocity[0] >= float(accepted.velocity[0])
    assert still_walking.hold
    stopped = teleop.step(intent_from_key("SPACE", pressed=True))
    drop = float(still_walking.velocity[0]) - float(stopped.velocity[0])
    assert 0.0 < drop <= controls["linear_accel"] * contract.POLICY_DT + 1e-6
    for _ in range(60):
        stopped = teleop.step(intent_from_key("NONE"))
    assert np.allclose(stopped.velocity, 0.0)
    assert not stopped.hold


def test_teleop_opposite_key_reverses_the_latched_direction():
    controls = load_controls(paths.CONTROLS)
    teleop = Teleop(controls)
    teleop.step(intent_from_key("ENTER", pressed=True))
    for _ in range(40):
        teleop.step(intent_from_key("W"))
    forward = teleop.step(intent_from_key("NONE")).velocity[0]
    assert forward > 0.0
    # S replaces the latched forward command; the ramp still applies.
    for _ in range(40):
        back = teleop.step(intent_from_key("S"))
    assert back.velocity[0] < 0.0
    assert back.velocity[0] >= -controls["backward_speed"] - 1e-6


def test_teleop_tcp_step_and_home():
    controls = load_controls(paths.CONTROLS)
    teleop = Teleop(controls)
    teleop.step(intent_from_key("ENTER", pressed=True))
    start = teleop.step(intent_from_key("NONE")).goal
    moved = teleop.step(intent_from_key("I")).goal
    assert moved[0] > start[0]
    assert moved[0] - start[0] <= controls["tcp_speed"] * contract.POLICY_DT + 1e-9
    home = teleop.step(intent_from_key("G", pressed=True)).goal
    assert np.allclose(home, controls["home"])


def test_disabled_ignores_motion_but_keeps_goal():
    controls = load_controls(paths.CONTROLS)
    teleop = Teleop(controls)
    teleop.step(intent_from_key("ENTER", pressed=True))
    teleop.step(intent_from_key("I"))
    teleop.step(intent_from_key("X", pressed=True))
    behind = teleop.step(intent_from_key("I"))
    assert not behind.enabled and np.allclose(behind.velocity, 0.0)
    assert behind.goal[0] > controls["home"][0]


def test_manifest_identity_matches_packaged_model():
    report = policy.verify(paths.DEFAULT_POLICY, paths.DEFAULT_MANIFEST)
    assert report["contract"] == contract.CONTRACT
    assert report["status"] == "diagnostic_only"
    assert report["arm_scale"] == pytest.approx(0.2)
    manifest = json.loads(Path(paths.DEFAULT_MANIFEST).read_text())
    assert manifest["onnx_sha256"] == report["onnx_sha256"]


class FakeLegs:
    def __init__(self):
        self.calls = []

    def hold(self, legs):
        self.calls.append(("hold", np.asarray(legs).copy()))

    def ramp(self, target, duration, stop=None):
        self.calls.append(("ramp", np.asarray(target).copy()))
        return True

    def damping(self, kd=8.0):
        self.calls.append(("damping", None))


class FakeArm:
    available = True

    def __init__(self):
        self.targets, self.released = [], False

    def set_target(self, joints):
        self.targets.append(np.asarray(joints).copy())

    def release(self):
        self.released = True


def test_shutdown_returns_to_start_pose_and_fault_only_damps(monkeypatch):
    from play_mimic_infer import run

    monkeypatch.setattr(run.time, "sleep", lambda _: None)
    clock = iter(np.arange(0.0, 1000.0, 0.5))
    monkeypatch.setattr(run.time, "monotonic", lambda: float(next(clock)))
    stand = contract.DEFAULT_Q[:12].copy()
    rest = np.array([0.08, 1.22, -2.76] * 4, np.float32)  # lying pose measured on the robot
    home = np.arange(6, dtype=np.float32)

    legs, arm = FakeLegs(), FakeArm()
    run._shutdown(legs, arm, stand, rest, home, lower=True)
    kinds = [kind for kind, _ in legs.calls]
    ramps = [value for kind, value in legs.calls if kind == "ramp"]
    assert len(ramps) == 1 and np.allclose(ramps[0], rest)
    assert all(np.allclose(v, stand) for k, v in legs.calls if k == "hold")
    assert kinds.index("ramp") < kinds.index("damping") and kinds[-1] == "damping"
    assert np.allclose(arm.targets[-1], home) and arm.released

    legs, arm = FakeLegs(), FakeArm()
    run._shutdown(legs, arm, stand, rest, home, lower=False)
    assert {kind for kind, _ in legs.calls} == {"damping"}
    assert not arm.targets and arm.released


def test_standing_pose_is_the_policy_default_not_a_lying_pose():
    assert not hasattr(contract, "STAND_Q")
    # thigh 0.8 / calf -1.5 is upright; the lying pose has thigh ~1.2-1.4, calf ~-2.7
    assert np.allclose(contract.DEFAULT_Q[1:12:3], 0.8)
    assert np.allclose(contract.DEFAULT_Q[2:12:3], -1.5)


def bare_legs(speeds, monkeypatch):
    """Go2Legs without the SDK: only the fields wait_still / _release read."""
    import threading
    from types import SimpleNamespace

    from play_mimic_infer import robot_io

    clock = {"t": 0.0}
    monkeypatch.setattr(robot_io.time, "sleep", lambda dt: clock.__setitem__("t", clock["t"] + dt))
    legs = object.__new__(robot_io.Go2Legs)
    legs._now = lambda: clock["t"]
    legs._lock = threading.Lock()
    legs._ids = robot_io.LEG_IDS
    motors = [SimpleNamespace(dq=0.0) for _ in range(20)]
    legs._state = SimpleNamespace(motor_state=motors)

    def update():
        speed = speeds(clock["t"])
        for motor in motors:
            motor.dq = speed
        return clock["t"]

    legs._now = update
    return legs, clock


def test_wait_still_waits_for_the_legs_to_stop(monkeypatch):
    # Moving for 2 s (StandDown in progress), then at rest.
    legs, clock = bare_legs(lambda t: 1.0 if 0.2 < t < 2.0 else 0.0, monkeypatch)
    assert legs.wait_still()
    assert 2.5 <= clock["t"] < 3.0  # 0.5 s of quiet after the motion ends

    legs, clock = bare_legs(lambda t: 1.0, monkeypatch)
    assert not legs.wait_still(timeout=6.0)
    assert clock["t"] >= 6.0


class FakeSwitcher:
    def __init__(self, log):
        self.log, self.active = log, True

    def CheckMode(self):
        return 0, {"name": "normal" if self.active else ""}

    def ReleaseMode(self):
        self.log.append("release")
        self.active = False
        return 0, None


class FakeSport:
    def __init__(self, log):
        self.log = log

    def StandDown(self):
        self.log.append("stand_down")
        return 0


def test_motion_service_is_released_only_after_the_robot_is_still(monkeypatch):
    log = []
    legs, _ = bare_legs(lambda t: 0.0, monkeypatch)
    legs.wait_still = lambda: log.append("still") or True
    assert legs._release(FakeSport(log), FakeSwitcher(log)) is True
    assert log == ["stand_down", "still", "release"]

    log = []
    legs.wait_still = lambda: False
    switcher = FakeSwitcher(log)
    with pytest.raises(RuntimeError):
        legs._release(FakeSport(log), switcher)
    assert "release" not in log and switcher.active

    log = []
    idle = FakeSwitcher(log)
    idle.active = False
    assert legs._release(FakeSport(log), idle) is False and log == []


def test_hold_sends_twice_for_100hz(monkeypatch):
    import threading
    from types import SimpleNamespace

    from play_mimic_infer import robot_io

    sleeps = []
    monkeypatch.setattr(robot_io.time, "sleep", sleeps.append)
    legs = object.__new__(robot_io.Go2Legs)
    legs._lock = threading.Lock()
    legs._kp, legs._kd = 60.0, 2.0
    legs._ids = robot_io.LEG_IDS
    legs._cmd = SimpleNamespace(
        motor_cmd=[SimpleNamespace(q=0, dq=0, kp=0, kd=0, tau=0) for _ in range(20)], crc=0
    )
    legs._crc = SimpleNamespace(Crc=lambda _: 0)
    legs._publisher = SimpleNamespace(
        Write=lambda _: legs.__dict__.setdefault("writes", []).append(1)
    )
    legs.hold(np.zeros(12, np.float32))
    assert len(legs.writes) == 2 and sleeps == [0.01]


def test_version_subcommand(capsys):
    from play_mimic_infer import __version__
    from play_mimic_infer.main import main

    assert main(["version"]) == 0
    assert capsys.readouterr().out.strip() == __version__


def test_stop_signals_only_a_run_process(monkeypatch):
    from play_mimic_infer import stop

    sent = []
    monkeypatch.setattr(
        stop, "_running", lambda: [(4242, ["python", "-m", "play_mimic_infer.main", "run"])]
    )
    monkeypatch.setattr(stop.os, "kill", lambda pid, sig: sent.append((pid, sig)))
    monkeypatch.setattr(stop, "Path", lambda _: type("Alive", (), {"exists": lambda self: True})())
    calls = iter([0.0, 0.1, 1.1])
    monkeypatch.setattr(stop.time, "monotonic", lambda: next(calls))
    monkeypatch.setattr(stop.time, "sleep", lambda _: None)

    assert stop.run(type("A", (), {"timeout": 1.0})()) == 0
    assert sent[0] == (4242, stop.signal.SIGINT)  # damping shutdown, not kill
    assert sent[-1] == (4242, stop.signal.SIGTERM)  # only after the timeout


def test_stop_reports_when_nothing_is_running(monkeypatch, capsys):
    from play_mimic_infer import stop
    from play_mimic_infer.main import main

    monkeypatch.setattr(stop, "_running", list)
    assert main(["stop"]) == 1
    assert "没有正在运行" in capsys.readouterr().out


def test_sigterm_runs_the_same_shutdown_as_ctrl_c():
    import signal

    from play_mimic_infer import run

    with pytest.raises(KeyboardInterrupt):
        run._raise_interrupt(signal.SIGTERM, None)


def test_arm_servo_stops_after_repeated_write_failures(monkeypatch):
    from play_mimic_infer import arm_servo

    servo = arm_servo.AirbotServo.__new__(arm_servo.AirbotServo)
    servo.mode = "mit"
    servo.period, servo._running = 0.0, None
    servo.available, servo.reason = True, ""
    servo._lpfs = [arm_servo.OnlineVariableStepLPF(fc=100) for _ in range(6)]
    servo._eef = None

    class Arm:
        def __init__(self):
            self.calls = 0

        def mit(self, *args, **kwargs):
            self.calls += 1
            return False  # every write aborted

    servo._arm = Arm()

    import threading

    servo._running = threading.Event()
    servo._running.set()

    def sleep(_):
        if servo._arm.calls >= 25:
            servo._running.clear()

    monkeypatch.setattr(arm_servo.time, "sleep", sleep)
    servo._loop()
    assert servo.available is False
    assert "CAN 写入连续失败" in servo.reason
    assert servo._arm.calls == arm_servo.AirbotServo.MAX_WRITE_FAILURES


def test_probe_writes_fails_when_bus_rejects(monkeypatch):
    from types import SimpleNamespace

    from play_mimic_infer import arm_servo

    servo = arm_servo.AirbotServo.__new__(arm_servo.AirbotServo)
    servo.mode = "mit"
    servo.reason = ""
    monkeypatch.setattr(arm_servo.time, "sleep", lambda _: None)

    class Arm:
        def __init__(self, ok):
            self.ok = ok
            self.calls = 0

        def state(self):
            return SimpleNamespace(pos=[0.0] * 6)

        def mit(self, *args, **kwargs):
            self.calls += 1
            return self.ok

    servo._arm = Arm(ok=True)
    assert servo._probe_writes() is True

    servo._arm = Arm(ok=False)
    assert servo._probe_writes() is False
    assert servo._arm.calls == 5


def test_can_bitrate_reads_native_and_slcan(monkeypatch):
    from types import SimpleNamespace

    from play_mimic_infer import check as check_mod

    def fake(details, procs):
        def run(cmd, **kwargs):
            return SimpleNamespace(stdout=details if cmd[0] == "ip" else procs)

        return run

    native = "7: can0: <NOARP,UP> mtu 16\n link/can bitrate 1000000 sample-point 0.750"
    slcan = "7: can0: <NOARP,UP,LOWER_UP> mtu 16\n link/can promiscuity 0"
    monkeypatch.setattr(check_mod.subprocess, "run", fake(native, ""))
    assert check_mod.can_bitrate("can0") == "1000 kbit/s"
    # The Go2 NX: slcand -o -c -f -s8 -S 3000000 /dev/ttyCAN0 can0
    monkeypatch.setattr(
        check_mod.subprocess,
        "run",
        fake(slcan, "743 /usr/bin/slcand -o -c -f -s8 -S 3000000 /dev/ttyCAN0 can0\n"),
    )
    assert check_mod.can_bitrate("can0") == "1000 kbit/s (slcand -s8)"
    monkeypatch.setattr(check_mod.subprocess, "run", fake(slcan, ""))
    assert check_mod.can_bitrate("can0") is None


def test_arm_servo_keeps_the_executor_alive_until_release(monkeypatch):
    """Regression: the executor was a local in connect() and died on return."""
    import sys
    import types

    from play_mimic_infer import arm_servo

    alive = {"executor": False}

    class Executor:
        def __init__(self):
            alive["executor"] = True

        def __del__(self):
            alive["executor"] = False

        def get_io_context(self):
            return object()

    class Arm:
        def init(self, *args):
            return True

        def set_param(self, *args):
            return True

        def enable(self):
            return True

        def disable(self):
            assert alive["executor"], "disable needs the io threads"

        def uninit(self):
            assert alive["executor"]

        def state(self):
            return types.SimpleNamespace(pos=[0.0] * 6, vel=[0.0] * 6)

        def mit(self, *args):
            return alive["executor"]  # a write completes only while the executor lives

    kinds = types.SimpleNamespace(OD=0, DM=1, NA=2, G2=3, PVT=4, MIT=6, UINT32_LE=5)
    fake = types.SimpleNamespace(
        Play=types.SimpleNamespace(create=lambda *a: Arm()),
        EEF1=types.SimpleNamespace(create=lambda *a: (_ for _ in ()).throw(RuntimeError())),
        MotorType=kinds,
        EEFType=kinds,
        MotorControlMode=kinds,
        ParamType=kinds,
        create_asio_executor=lambda n: Executor(),
    )
    monkeypatch.setitem(sys.modules, "airbot_hardware_py", fake)
    monkeypatch.setattr(arm_servo.time, "sleep", lambda _: None)
    monkeypatch.setattr(arm_servo.threading.Thread, "start", lambda self: None)
    monkeypatch.setattr(arm_servo.threading.Thread, "join", lambda self, timeout=None: None)

    servo = arm_servo.AirbotServo(mode="mit")
    assert servo.connect() is True
    assert alive["executor"], "executor must survive connect()"
    assert servo._write([0.0] * 6) is True
    servo.release()
    assert not alive["executor"]


def _synthetic_dir(tmp_path, hz=4.0, seconds=10.0, rate=50.0):
    """npz trace with a 4 Hz arm2 swing and 30 Hz dq noise, the shape of the real symptom."""
    n = int(seconds * rate)
    t = np.arange(n) / rate
    q = np.zeros((n, 18), np.float32)
    dq = np.zeros((n, 18), np.float32)
    q[:, 13] = 0.05 * np.sin(2 * np.pi * hz * t)
    dq[:, 13] = 0.8 * np.sin(2 * np.pi * 30 * t)
    goal = np.tile([0.25, 0.0, 0.25], (n, 1)).astype(np.float32)
    np.savez_compressed(
        tmp_path / "trace.npz",
        t=t,
        q=q,
        dq=dq,
        goal=goal,
        velocity=np.zeros((n, 3), np.float32),
        action=np.zeros((n, 18), np.float32),
        target=np.zeros((n, 18), np.float32),
        obs=np.zeros((n, 76), np.float32),
        enabled=np.ones(n),
        fault=np.array([""] * n),
    )
    return tmp_path


def test_report_finds_the_oscillation_frequency(tmp_path):
    from play_mimic_infer import report

    _synthetic_dir(tmp_path)
    assert report.run(type("A", (), {"dir": str(tmp_path)})()) == 0
    data = json.loads((tmp_path / "report.json").read_text())
    arm2 = data["joints"]["arm2"]
    assert arm2["hz"] == pytest.approx(4.0, abs=0.3)
    assert arm2["pp"] == pytest.approx(0.1, abs=0.01)
    assert arm2["hf_dq"] > 0.3  # the noisy velocity reading is visible


def test_replay_builds_frames_and_points(tmp_path):
    from play_mimic_infer import replay

    _synthetic_dir(tmp_path)
    data = replay.build(tmp_path)
    assert data["frames"][0][0] == 0.0  # time starts at the run, not at the clock
    assert len(data["frames"][0][1]) == 23  # 4 legs x 4 + 6 joints + tcp
    assert len(data["curves"]["q"]) == len(data["curves"]["dq"])


def test_mcap_record_and_read_back(tmp_path):
    pytest.importorskip("mcap")
    from play_mimic_infer import report
    from play_mimic_infer.record import McapRecorder

    record = McapRecorder(tmp_path / "run.mcap")
    assert record.start()
    for i in range(200):
        t = i * 0.01
        q = [0.05 * np.sin(2 * np.pi * 4.0 * t)] * 6
        record.add("/arm/state", {"t": t, "q": q, "dq": [0.0] * 6})
        record.add("/legs/state", {"t": t, "q": [0.0] * 12, "dq": [0.0] * 12})
        if i % 2 == 0:
            record.add(
                "/policy",
                {
                    "t": t,
                    "obs": [0.0] * 76,
                    "action": [0.0] * 18,
                    "target": [0.0] * 18,
                    "velocity": [0, 0, 0],
                    "goal": [0.25, 0, 0.25],
                    "enabled": True,
                },
            )
    record.close()
    topics, source = report.load(tmp_path)
    assert source == "run.mcap"
    assert len(topics["/arm/state"]) == 200
    assert len(topics["/policy"]) == 100


def test_joint_sampler_joins_after_stop():
    """Regression: `self._stop` shadowed Thread._stop(), so join() raised TypeError."""

    import numpy as np

    from play_mimic_infer import run as run_mod

    class Legs:
        def sample(self):
            return (
                np.zeros(12, np.float32),
                np.zeros(12, np.float32),
                np.zeros(3, np.float32),
                np.zeros(4, np.float32),
                0.0,
            )

    class Arm:
        available = False

    class Record:
        def add(self, *args):
            pass

    sampler = run_mod.JointSampler(Legs(), Arm(), Record(), period=0.001)
    sampler.start()
    sampler.stop()
    sampler.join(timeout=1.0)  # raised TypeError before the rename
    assert not sampler.is_alive(), "sampler must exit when stopped"


def test_report_reads_a_recording_whose_writer_never_finished(tmp_path):
    """A run killed at close leaves no footer; the linear reader must still recover it."""
    pytest.importorskip("mcap")
    import json

    from mcap.writer import CompressionType, Writer

    from play_mimic_infer import report

    with (tmp_path / "run.mcap").open("wb") as stream:
        writer = Writer(stream, compression=CompressionType.NONE)
        writer.start()
        schema = writer.register_schema("json", "json", b"{}")
        for topic in ("/policy", "/arm/state", "/legs/state"):
            channel = writer.register_channel(topic, "json", schema, {})
            for i in range(4000):  # past one 1 MiB chunk: the writer only writes a chunk when full
                writer.add_message(
                    channel, i, json.dumps({"t": i * 0.02, "q": [0.0] * 60}).encode(), i
                )
        stream.flush()  # and no writer.finish(): the file ends without a footer
    topics, source = report.load(tmp_path)
    assert source == "run.mcap"
    assert len(topics["/arm/state"]) > 0


def test_viewer_build_and_joint_names(tmp_path):
    """The viser page itself is exercised in a browser; the data prep is testable here."""
    from play_mimic_infer import viewer

    _synthetic_dir(tmp_path)
    data = viewer.build(tmp_path)
    assert len(data["t"]) == len(data["q"])
    assert data["t"][0] == 0.0
    run = viewer._window(data["t"], data["q"], 300, 13, 0.02)
    assert len(run) == 3 and len(run[0]) <= 2 * viewer.WINDOW + 1
    names = viewer.joint_names(18)
    assert names[12:] == [f"arm{k}" for k in range(1, 7)] and len(names) == 18
    assert "使能" in viewer._status(data, 0) or data["policy"] == []
