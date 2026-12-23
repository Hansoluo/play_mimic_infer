"""Stop a running `play_mimic_infer run` or `web` process.

Deliberately does not import the run path: loading onnxruntime and the arm takes a
second, and `stop` must work from a second SSH session without touching the CAN bus.

SIGINT first, because `run` maps it to the damping-only shutdown (the arm is put down in a
known posture, the legs are damped). SIGTERM only if that does not end the loop; `run` also
maps SIGTERM to that shutdown, so the escalation never kills the process mid-posture.
"""

import os
import signal
import time
from pathlib import Path

MARKER = "play_mimic_infer.main"


def _running():
    me = os.getpid()
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit() or int(entry.name) == me:
            continue
        try:
            argv = [
                a.decode(errors="replace")
                for a in entry.joinpath("cmdline").read_bytes().split(b"\0")
                if a
            ]
        except OSError:  # the process ended between listing and reading
            continue
        if any(MARKER in arg for arg in argv) and ("run" in argv or "web" in argv):
            yield int(entry.name), argv


def run(args):
    found = list(_running())
    if not found:
        print("没有正在运行的 play_mimic_infer run/web 进程", flush=True)
        return 1
    for pid, argv in found:
        print(f"[stop] SIGINT {pid}：{' '.join(argv[:6])}", flush=True)
        try:
            os.kill(pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    deadline = time.monotonic() + args.timeout
    while time.monotonic() < deadline:
        if not any(Path(f"/proc/{pid}").exists() for pid, _ in found):
            print("[stop] 已退出（阻尼停机）", flush=True)
            return 0
        time.sleep(0.1)
    for pid, _ in found:
        try:
            os.kill(pid, signal.SIGTERM)
            print(f"[stop] {args.timeout:g}s 未退出，SIGTERM {pid}", flush=True)
        except ProcessLookupError:
            pass
    return 0
