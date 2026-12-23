"""Viser replay: the real URDF meshes in the browser, with playback and joint plots.

This is the viewer to use on a laptop: viser carries the scene over websocket, so the
robot appears with its meshes, the camera orbits, and the GUI carries the transport
controls and the q/dq curves. The NX cannot install viser (no network), so `replay`
falls back to the single-page HTML renderer there.

The mesh files are not shipped: they are 42 MB and live in the training repository.
Set PLAY_MIMIC_INFER_MESHES if the default lookup does not find them.
"""

import os
import socket
import tempfile
import threading
import time
from pathlib import Path

import numpy as np

from . import paths
from .replay import frames
from .report import load

BASE_HEIGHT = 0.32  # body centre above the floor in the standing pose; a run has no base pose
LEGS = ("FL", "FR", "RL", "RR")


def mesh_dir(urdf_path):
    """Where the URDF's ../meshes lands. Not shipped; resolved from the training repo."""
    override = os.environ.get("PLAY_MIMIC_INFER_MESHES", "")
    candidates = [
        Path(override) if override else None,  # Path("") is ".", which always exists
        Path(urdf_path).resolve().parent.parent / "meshes",
        Path(urdf_path).resolve().parents[3]
        / "play_supermimic/models/robot/go2_airbot_play/meshes",
    ]
    for path in candidates:
        if path is not None and path.is_dir():
            return path
    raise SystemExit(
        "找不到 URDF 网格：设置 PLAY_MIMIC_INFER_MESHES 指向 "
        "play_supermimic/models/robot/go2_airbot_play/meshes"
    )


def build(directory):
    """Playback data: uniform grid, joints in policy/URDF order, key events."""
    topics, source = load(directory)
    t, q = frames(topics)
    t = t - t[0]
    policy = topics.get("policy") or topics.get("/policy") or []
    events = []
    if policy:
        t0 = policy[0]["t"]
        events = [
            (round(r["t"] - t0, 1), r.get("name", "?"))
            for r in topics.get("/event", [])
            if r.get("kind") == "key"
        ]
    return {"source": source, "t": t, "q": q, "events": events, "policy": policy}


def joint_names(count):
    return [f"{leg}_{j}" for leg in LEGS for j in ("hip", "thigh", "calf")] + [
        f"arm{k}" for k in range(1, count - 11)
    ]


def run(args):
    import viser
    from viser.extras import ViserUrdf

    data = build(args.dir)
    t, q = data["t"], data["q"]
    dt = float(np.median(np.diff(t))) if len(t) > 1 else 0.01

    urdf_path = Path(paths.URDF)
    if not urdf_path.exists():  # source checkout without PLAY_MIMIC_INFER_ROOT
        urdf_path = Path(__file__).resolve().parents[2] / "resources/urdf/go2_airbot_play.urdf"
    # Point the URDF's ../meshes at wherever the meshes actually are, in a scratch copy.
    scratch = Path(tempfile.mkdtemp(prefix="pmi-urdf-"))
    patched = scratch / "robot.urdf"
    patched.write_text(urdf_path.read_text().replace("../meshes/", f"{mesh_dir(urdf_path)}/"))

    server = viser.ViserServer(host=args.host, port=args.port, label="play_mimic_infer")
    server.scene.add_grid("/floor", width=4.0, height=4.0, plane="xy", cell_size=0.1)
    server.scene.add_frame("/robot", show_axes=False, position=(0.0, 0.0, BASE_HEIGHT))
    urdf = ViserUrdf(
        server, patched, root_node_name="/robot", mesh_color_override=(0.80, 0.82, 0.85)
    )

    state = {"i": 0.0, "playing": False, "speed": 1.0, "loop": True}
    lock = threading.Lock()

    with server.gui.add_folder("回放"):
        play = server.gui.add_button("▶ 播放", color="green")
        speed = server.gui.add_dropdown("速度", ("0.25×", "0.5×", "1×", "2×"), initial_value="1×")
        loop = server.gui.add_checkbox("循环", True)
        seek = server.gui.add_slider("进度", 0.0, float(len(t) - 1), 1.0, 0.0)
        clock = server.gui.add_markdown("")

    with server.gui.add_folder("信号"):
        joint = server.gui.add_dropdown(
            "关节", tuple(joint_names(q.shape[1])), initial_value="arm2"
        )
        plot = _add_plot(server, t, q, 13, dt, "arm2")

    with server.gui.add_folder("实时状态"):
        status = server.gui.add_markdown("")
        server.gui.add_markdown(_summary(data, dt))

    def show(index):
        index = int(index)
        urdf.update_cfg(q[index])
        seek.value = float(index)
        clock.content = _clock(t[index], q[index])
        status.content = _status(data, index)
        plot.data = _window(t, q, index, joint_names(q.shape[1]).index(joint.value), dt)

    @play.on_click
    def _(_):
        with lock:
            state["playing"] = not state["playing"]
        play.label = "❚❚ 暂停" if state["playing"] else "▶ 播放"

    @speed.on_update
    def _(_):
        with lock:
            state["speed"] = float(speed.value.rstrip("×"))

    @loop.on_update
    def _(_):
        with lock:
            state["loop"] = bool(loop.value)

    @seek.on_update
    def _(_):
        with lock:
            state["i"] = seek.value
        show(seek.value)

    @joint.on_update
    def _(_):
        nonlocal plot
        index = joint_names(q.shape[1]).index(joint.value)
        plot.remove()
        plot = _add_plot(server, t, q, index, dt, joint.value)

    def playback():
        last = time.monotonic()
        while True:
            time.sleep(0.01)
            now = time.monotonic()
            step, last = now - last, now
            with lock:
                if not state["playing"]:
                    continue
                state["i"] += step / dt * state["speed"]
                if state["i"] >= len(t) - 1:
                    state["i"] = 0.0 if state["loop"] else float(len(t) - 1)
                    if not state["loop"]:
                        state["playing"] = False
                        play.label = "▶ 播放"
                index = int(state["i"])
            show(index)

    threading.Thread(target=playback, name="playback", daemon=True).start()
    server.initial_camera.position = (1.15, -1.05, 0.75)
    server.initial_camera.look_at = (0.05, 0.0, 0.22)
    print(f"回放：http://{_lan_ip()}:{args.port}/    （{args.dir}，Ctrl-C 退出）", flush=True)
    try:
        server.sleep_forever()
    except KeyboardInterrupt:
        pass
    return 0


WINDOW = 300  # +-3 s at 100 Hz: a few periods of the 3-4 Hz oscillation, in context


def _add_plot(server, t, q, index, dt, label):
    from viser import uplot

    series = (
        uplot.Series(label="x", stroke="#5b6570"),
        uplot.Series(label="q rad", stroke="#6f9ad0", width=1.5),
        uplot.Series(label="dq rad/s", stroke="#e8501f", width=1),
    )
    return server.gui.add_uplot(
        _window(t, q, 0, index, dt), series, title=f"{label}  q · dq", aspect=2.0
    )


def _window(t, q, index, column, dt):
    lo, hi = max(0, index - WINDOW), min(len(t), index + WINDOW)
    return (t[lo:hi], q[lo:hi, column], np.gradient(q[:, column], dt)[lo:hi])


def _status(data, index):
    policy = data["policy"]
    if not policy:
        return ""
    row = policy[min(len(policy) - 1, int(index * len(policy) / max(1, len(data["t"]))))]
    velocity = " ".join(f"{v:+.2f}" for v in row.get("velocity", (0, 0, 0)))
    goal = " ".join(f"{v:+.2f}" for v in row.get("goal", (0, 0, 0)))
    enabled = "使能" if row.get("enabled") else "未使能"
    return f"**{enabled}** · 速度 `{velocity}` m/s · 目标 `{goal}`"


def _clock(t, q):
    return f"t **{t:6.2f} s** · 臂 " + " ".join(f"{v:+.2f}" for v in q[12:])


def _summary(data, dt):
    events = data["events"]
    rate = 1.0 / dt
    keys = " · ".join(f"{name}@{at:.0f}s" for at, name in events[:12]) or "无"
    return f"`{data['source']}` · {len(data['t']) / rate:.1f} s · {rate:.0f} Hz\n\n按键 {len(events)} 次：{keys}"


def _lan_ip():
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.connect(("8.8.8.8", 9))
        return probe.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        probe.close()
