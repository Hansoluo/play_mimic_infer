"""Read-only pre-flight: every check here runs without publishing to rt/lowcmd.

`play_mimic_infer check` is the V0 acceptance gate. It never enables the Go2 motors and
never initialises the arm; anything it cannot prove is reported as unverified.
"""

import json
import os
import socket
import subprocess
import time

import numpy as np

from . import contract, paths, policy
from .ground import GROUND_ORIGIN_Z, HEIGHT_VERIFIED
from .kinematics import ArmKinematics, nominal_hold_target
from .teleop import Teleop, intent_from_key, load_controls


def _result(name, ok, detail):
    return {"check": name, "ok": bool(ok), "detail": detail}


def can_bitrate(iface):
    """Bitrate text for the report, or None when it cannot be read.

    Native CAN drivers expose it through `ip -details`. An slcan interface does not: its
    speed is the `-sN` option of the slcand process, so a missing value is not a fault.
    """
    try:
        out = subprocess.run(
            ["ip", "-details", "link", "show", iface],
            capture_output=True,
            text=True,
            timeout=3,
            check=False,
        ).stdout.split()
        for token, value in zip(out, out[1:]):
            if token == "bitrate":
                return f"{int(value) // 1000} kbit/s"
        procs = subprocess.run(
            ["pgrep", "-af", "slcand"], capture_output=True, text=True, timeout=3, check=False
        ).stdout
    except Exception:  # noqa: BLE001
        return None
    speeds = {"-s8": "1000 kbit/s", "-s6": "500 kbit/s", "-s5": "250 kbit/s"}
    for line in procs.splitlines():
        if iface in line.split():
            for flag, text in speeds.items():
                if flag in line.split():
                    return f"{text} (slcand {flag})"
            return "slcan，速率未知"
    return None


def can_interfaces():
    try:
        out = subprocess.run(
            ["ip", "-br", "link"], capture_output=True, text=True, timeout=3, check=False
        ).stdout
    except Exception:  # noqa: BLE001
        return []
    return [line.split()[0] for line in out.splitlines() if line.split()[0].startswith("can")]


def check_assets(manifest_path, onnx_path):
    report = policy.verify(onnx_path, manifest_path)
    legs = "观测 76 → 动作 18"
    return _result(
        "model_identity",
        True,
        f"{report['run_id']}/{report['snapshot']} sha {report['onnx_sha256'][:12]} {legs}",
    ), report


def check_onnx(onnx_path):
    session = policy.OnnxPolicy(onnx_path)
    action = session(np.zeros(76, dtype=np.float32))
    return _result(
        "onnx_runtime",
        np.isfinite(action).all() and action.shape == (18,),
        f"dry-run action |a|max={float(np.abs(action).max()):.3f}",
    )


def check_kinematics():
    kin = ArmKinematics(paths.URDF)
    tcp = kin.tcp(contract.DEFAULT_Q[12:])
    motor = __import__("yaml").safe_load(paths.MOTOR.read_text())
    hold = nominal_hold_target(kin, motor["kp"][12:], motor["torque_limit"][12:])
    return _result(
        "arm_kinematics",
        bool(np.isfinite(tcp).all()),
        f"tcp@q0={np.round(tcp, 4).tolist()} hold={np.round(hold, 3).tolist()}",
    )


def check_command_layer():
    controls = load_controls(paths.CONTROLS)
    teleop = Teleop(controls)
    teleop.step(intent_from_key("ENTER", pressed=True))
    for _ in range(int(controls["walk_settle_steps"]) + 5):
        accepted = teleop.step(intent_from_key("W"))
    ok = accepted.enabled and abs(float(accepted.velocity[0])) > 0.1
    return _result(
        "command_layer",
        ok,
        f"walk release after {controls['walk_settle_steps']} settle steps, vx={accepted.velocity[0]:.2f}",
    )


def check_legs(net, timeout=8.0):
    from .robot_io import Go2Legs

    legs = Go2Legs(net)
    ok = legs.wait_ready(timeout)
    if not ok:
        return _result("go2_lowstate", False, f"no rt/lowstate on {net} within {timeout:.0f}s")
    snap = legs.snapshot(np.zeros(6), np.zeros(6), time.monotonic())
    age_ms = (time.monotonic() - legs.source_time()) * 1000.0
    return _result(
        "go2_lowstate",
        snap.valid,
        f"q={np.round(snap.q[:12], 2).tolist()} age={age_ms:.1f}ms "
        f"up={np.round(snap.upvector, 2).tolist()}",
    )


def check_arm():
    can = can_interfaces()
    try:
        import airbot_hardware_py  # noqa: F401

        has_module = True
    except Exception as exc:  # noqa: BLE001
        has_module = False
        module_error = str(exc)
    if not can:
        return _result("arm", False, "no CAN interface; pass --require-arm to fail hard")
    if not has_module:
        return _result("arm", False, f"airbot_hardware_py missing: {module_error}")
    # Idle silence is normal: the motors answer commands, they do not broadcast. Whether the
    # arm is alive is decided by the write probe in `run`, which needs the motors enabled.
    rate = can_bitrate(can[0]) or "位率未知"
    return _result("arm", True, f"{can[0]} {rate}；臂是否在线由 run 启动时的写入探针确认")


def check_ground():
    from .contract import DEFAULT_Q
    from .kinematics import ArmKinematics, LegKinematics

    height = LegKinematics().base_height(DEFAULT_Q[:12], (0.0, 0.0, 1.0))
    origin = height + ArmKinematics().mount_pos[2]
    verified = "verified" if HEIGHT_VERIFIED else "not verified on the robot"
    return _result(
        "ground_frame",
        abs(origin - GROUND_ORIGIN_Z) < 0.02,
        f"armbase {origin:.3f} m at the standing pose (frame G {GROUND_ORIGIN_Z:.3f} m); "
        f"height from leg angles + IMU tilt, {verified}",
    )


def run(args):
    from .paths import DEFAULT_MANIFEST, DEFAULT_POLICY

    manifest = args.manifest or DEFAULT_MANIFEST
    onnx = args.policy or DEFAULT_POLICY
    results = []
    try:
        check, report = check_assets(manifest, onnx)
        results.append(check)
        print(json.dumps({"model": report}, ensure_ascii=False))
    except Exception as exc:  # noqa: BLE001
        results.append(_result("model_identity", False, str(exc)))
    for fn in (check_onnx,):
        try:
            results.append(fn(onnx))
        except Exception as exc:  # noqa: BLE001
            results.append(_result("onnx_runtime", False, str(exc)))
    for fn in (check_kinematics, check_command_layer, check_ground):
        try:
            results.append(fn())
        except Exception as exc:  # noqa: BLE001
            results.append(_result(fn.__name__, False, str(exc)))
    try:
        results.append(check_legs(args.net))
    except Exception as exc:  # noqa: BLE001
        results.append(_result("go2_lowstate", False, str(exc)))
    try:
        results.append(check_arm())
    except Exception as exc:  # noqa: BLE001
        results.append(_result("arm", False, str(exc)))

    arm = next(r for r in results if r["check"] == "arm")
    hard = [r for r in results if not r["ok"] and r["check"] != "arm"]
    if args.require_arm and not arm["ok"]:
        hard.append(arm)
    verdict = {
        "host": socket.gethostname(),
        "arch": os.uname().machine,
        "results": results,
        "passed": not hard,
        "limitations": [
            "base height is estimated from the leg angles, not measured",
            "arm motors are not enabled by check",
            "chassis keys latch; the opposite key or Space stops walking",
        ],
    }
    print(json.dumps(verdict, indent=2, ensure_ascii=False))
    return 0 if verdict["passed"] else 1
