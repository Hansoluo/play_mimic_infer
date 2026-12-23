"""50 Hz control loop: terminal keys -> Teleop -> Controller -> Go2 legs + arm servo.

A terminal has no key-release events, so a key press acts for `key_hold_s` seconds and is
refreshed by the terminal's key repeat. Only one direction key is read at a time; steering
while walking is therefore not available from a plain SSH terminal.

The loop body lives in session.py; `run` drives it with terminal keys and `web` with the
browser console. The names below are re-exported for tests and callers of the old module.
"""

import select
import signal
import sys
import termios
import time  # noqa: F401 - test_core patches run.time.sleep / run.time.monotonic
import tty

from .session import (  # noqa: F401 - re-exported for tests
    JointSampler,
    Recorder,
    Session,
    TerminalSource,
    _key_name,
    _shutdown,
    drive,
)


def _raise_interrupt(signum, frame):
    raise KeyboardInterrupt


class Terminal:
    def __init__(self):
        self._fd = sys.stdin.fileno()
        self._saved = termios.tcgetattr(self._fd)

    def __enter__(self):
        tty.setcbreak(self._fd)
        return self

    def __exit__(self, *exc):
        termios.tcsetattr(self._fd, termios.TCSADRAIN, self._saved)

    def read(self):
        if not select.select([self._fd], [], [], 0)[0]:
            return None
        data = sys.stdin.read(1)
        if not data:
            raise EOFError("stdin closed")
        return data


def run(args):
    session = Session(args)
    code = session.open()
    if code is not None:
        return code

    # `play_mimic_infer stop` sends SIGTERM if SIGINT did not end the loop. Without a handler
    # that would kill the process mid-posture and leave the legs uncommanded; turning it into
    # the same exception as Ctrl-C routes it through the damping-only shutdown. A background
    # shell job (`... &`) is started with SIGINT ignored and Python keeps that, which is why
    # the first signal is often ignored.
    signal.signal(signal.SIGTERM, _raise_interrupt)

    with Terminal() as term:
        print("按 Enter 站立并保持（Q 退出）。", flush=True)
        return drive(session, TerminalSource(term, session.controls, session.record))
