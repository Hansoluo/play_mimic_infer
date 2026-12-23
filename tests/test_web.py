"""Unit tests for the web console layers: WebSource, Session phases, sim thread, camera."""

import time
from types import SimpleNamespace

import numpy as np
import pytest

from play_mimic_infer import contract, paths
from play_mimic_infer import session as session_mod
from play_mimic_infer.teleop import Intent, load_controls
from play_mimic_infer.web import WebSource


def test_web_source_keys_follow_microdog():
    src = WebSource(load_controls(paths.CONTROLS))
    src.key("W", True)
    intent, events = src.poll(time.monotonic(), session_mod.PHASE_RUNNING)
    assert intent.chassis == (1, 0) and not events  # forward
    src.key("Q", True)  # microdog turn left -> Teleop yaw
    intent, _ = src.poll(time.monotonic(), session_mod.PHASE_RUNNING)
    assert intent.chassis == (0, 1)
    src.key("E", True)
    intent, _ = src.poll(time.monotonic(), session_mod.PHASE_RUNNING)
    assert intent.chassis == (0, -1)
    src.key("S", True)
    intent, _ = src.poll(time.monotonic(), session_mod.PHASE_RUNNING)
    assert intent.chassis == (-1, 0)
    src.key("W", False)  # key release stops the latched walk
    intent, _ = src.poll(time.monotonic(), session_mod.PHASE_RUNNING)
    assert "stop" in intent.events and intent.chassis == (0, 0)


def test_web_source_arm_keys_events_and_deadman():
    src = WebSource(load_controls(paths.CONTROLS))
    src.key("I", True)
    intent, _ = src.poll(time.monotonic(), session_mod.PHASE_RUNNING)
    assert intent.tcp == (1, 0, 0)
    intent, _ = src.poll(time.monotonic() + 1.0, session_mod.PHASE_RUNNING)
    assert intent.tcp == (0, 0, 0)  # a single press acts for key_hold_s only
    src.key("G", True)
    src.key("SPACE", True)
    intent, _ = src.poll(time.monotonic(), session_mod.PHASE_RUNNING)
    assert intent.events == frozenset({"home", "stop"})
    src.key("W", True)
    intent, _ = src.poll(time.monotonic() + 1.0, session_mod.PHASE_RUNNING)
    assert intent.chassis == (0, 0)  # deadman: an unrefreshed hold expires
    with pytest.raises(ValueError):
        src.key("A", True)  # lateral strafe is not part of the policy contract


def test_web_source_lifecycle_is_phase_gated():
    src = WebSource(load_controls(paths.CONTROLS))
    src.key("Z", True)
    src.key("W", True)
    intent, events = src.poll(time.monotonic(), session_mod.PHASE_DAMPED)
    assert events == {"stand"} and intent.chassis == (0, 0)
    src.key("C", True)
    intent, events = src.poll(time.monotonic(), session_mod.PHASE_FAULT)
    assert events == set() and intent.chassis == (0, 0)
    src.push("clear_fault")
    _, events = src.poll(time.monotonic(), session_mod.PHASE_FAULT)
    assert events == {"clear_fault"}
    src.key("C", True)
    _, events = src.poll(time.monotonic(), session_mod.PHASE_RUNNING)
    assert events == {"down"}
    src.push("start")
    _, events = src.poll(time.monotonic(), session_mod.PHASE_DAMPED)
    assert events == {"start"}


def test_session_loop_phase_transitions(monkeypatch):
    clock = {"t": 0.0}
    monkeypatch.setattr(
        session_mod.time, "sleep", lambda dt: clock.__setitem__("t", clock["t"] + max(0.0, dt))
    )
    monkeypatch.setattr(session_mod.time, "monotonic", lambda: clock["t"])

    args = SimpleNamespace(legs_only=True, duration=None)
    sess = session_mod.Session(args, log=lambda *a, **k: None)
    calls, observed = [], []

    class Legs:
        def damping(self, kd=8.0):
            calls.append("damping")

        def hold(self, legs, repeat=2, period=0.01):
            calls.append("hold")

        def ramp(self, target, duration, stop=None, on_target=None):
            calls.append("ramp")
            if on_target is not None:
                on_target(np.zeros(12, np.float32))
            return True

    class Arm:
        available = False
        reason = "legs-only"

        def hold_here(self):
            calls.append("hold_here")

        def set_target(self, joints):
            calls.append("set_target")

        def positions(self):
            return np.zeros(6, np.float32)

        def velocities(self):
            return np.zeros(6, np.float32)

        def release(self):
            calls.append("release")

    class Record:
        def __init__(self):
            self.events = []

        def event(self, kind, **fields):
            self.events.append((kind, fields))

    sess.legs, sess.arm, sess.record = Legs(), Arm(), Record()
    sess.stand = contract.DEFAULT_Q[:12].copy()
    sess.rest = np.zeros(12, np.float32)
    sess.hold = np.zeros(6, np.float32)
    sess.add_observer(lambda target: observed.append(np.asarray(target).copy()))

    script = [
        (Intent(), set()),
        (Intent(), {"stand"}),
        (Intent(), {"down"}),
        (Intent(), {"stand"}),
        (Intent(), {"estop"}),
        (Intent(), set()),
        (Intent(), {"clear_fault"}),
        (Intent(), {"quit"}),
    ]

    class ScriptedSource:
        can_reset = True

        def poll(self, now, phase):
            return script.pop(0)

    fault, lower = sess.loop(ScriptedSource())
    assert (fault, lower) == (None, False)
    assert sess.phase == session_mod.PHASE_DAMPED and sess.fault is None
    assert calls.count("ramp") == 3  # stand, stow ramp, stand again
    assert "hold_here" in calls and "damping" in calls
    assert observed and all(target.shape == (18,) for target in observed)
    assert ("fault", {"fault": "estop"}) in sess.record.events


def test_session_start_stands_then_enables(monkeypatch):
    clock = {"t": 0.0}
    monkeypatch.setattr(
        session_mod.time, "sleep", lambda dt: clock.__setitem__("t", clock["t"] + max(0.0, dt))
    )
    monkeypatch.setattr(session_mod.time, "monotonic", lambda: clock["t"])
    args = SimpleNamespace(legs_only=True, duration=None)
    sess = session_mod.Session(args, log=lambda *a, **k: None)
    calls = []

    class Legs:
        safety_stop = False

        def damping(self, kd=8.0):
            pass

        def hold(self, legs, repeat=2, period=0.01):
            calls.append("hold")

        def ramp(self, target, duration, stop=None, on_target=None):
            calls.append("ramp")

        def leg_speed(self):
            return 0.01

        def snapshot(self, *a):
            raise AssertionError("start must enable before stepping the policy")

    class Arm:
        available = False
        reason = "legs-only"

        def hold_here(self):
            calls.append("hold_here")

        def positions(self):
            return np.zeros(6, np.float32)

        def velocities(self):
            return np.zeros(6, np.float32)

    class Record:
        def event(self, kind, **fields):
            pass

    sess.legs, sess.arm, sess.record = Legs(), Arm(), Record()
    sess.stand = contract.DEFAULT_Q[:12].copy()
    sess.rest = np.zeros(12, np.float32)
    script = [(Intent(), {"start"}), (Intent(), {"quit"})]

    class ScriptedSource:
        can_reset = True

        def poll(self, now, phase):
            return script.pop(0)

    fault, _ = sess.loop(ScriptedSource())
    assert fault is None and sess.phase == session_mod.PHASE_RUNNING
    assert sess.teleop.enabled
    assert "ramp" in calls and "hold_here" in calls


def test_sim_thread_consumes_targets_and_resets():
    from play_mimic_infer.sim import SimThread

    class FakeSim:
        def __init__(self):
            self.resets, self.steps = [], []

        def reset_from(self, q, quat, z):
            self.resets.append((np.array(q), np.array(quat), z))
            self.q = np.array(q, float)

        def step(self, target):
            self.steps.append(np.array(target, float))

        def pose(self):
            return np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0]), self.q

    sim = FakeSim()
    thread = SimThread(sim=sim)
    thread.start()
    try:
        thread.request_reset(np.zeros(18), [1.0, 0.0, 0.0, 0.0], 0.25)
        deadline = time.monotonic() + 1.0
        while not sim.resets and time.monotonic() < deadline:
            time.sleep(0.005)
        assert sim.resets and sim.resets[0][2] == pytest.approx(0.25)
        thread.set_target(np.ones(18))
        while not sim.steps and time.monotonic() < deadline:
            time.sleep(0.005)
        assert sim.steps and np.allclose(sim.steps[0], 1.0)
        assert thread.status()["active"]
    finally:
        thread.stop()
        thread.join(1.0)
    assert not thread.is_alive()


def test_jpeg_size_reads_sof_marker():
    from play_mimic_infer.camera import jpeg_size

    app0 = b"\xff\xe0" + (16).to_bytes(2, "big") + b"\x00" * 14
    sof0 = (
        b"\xff\xc0"
        + (17).to_bytes(2, "big")
        + b"\x08"
        + (480).to_bytes(2, "big")
        + (640).to_bytes(2, "big")
        + b"\x00" * 10
    )
    data = b"\xff\xd8" + app0 + sof0 + b"\xff\xd9"
    assert jpeg_size(data) == (640, 480)
    assert jpeg_size(b"not a jpeg") == (0, 0)
