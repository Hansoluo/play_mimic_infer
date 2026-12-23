"""MCAP recording: 100 Hz joint sampling, 50 Hz policy rows, events.

The joint sampler runs at 100 Hz so a few-hertz oscillation and its harmonics are visible;
the 50 Hz policy rows keep obs / action / target / command. A writer thread drains a bounded
queue: a full queue drops the sample and counts it, so the control loop never waits on disk.
Samples carry the monotonic time the state was received, because the delay from command to
feedback is one of the quantities this data exists to measure.
"""

import json
import queue
import threading
import time
from pathlib import Path

try:
    from mcap.writer import CompressionType, Writer
except ImportError:  # a bare source checkout may not have the wheel
    Writer = None
    CompressionType = None

POLICY_HZ = 50.0


class McapRecorder:
    def __init__(self, path, max_queue=20000):
        self.path = Path(path)
        self.enabled = Writer is not None
        self.reason = "" if self.enabled else "mcap 未安装，只写 trace.npz"
        self._queue = queue.Queue(max_queue)
        self._dropped = 0
        self._thread = None
        self._writer = self._file = None
        self._channels = {}

    def start(self):
        if not self.enabled:
            return False
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._file = self.path.open("wb")
        self._writer = Writer(self._file, compression=CompressionType.NONE)
        self._writer.start()
        schema = self._writer.register_schema("json", "json", b"{}")
        for topic in (
            "/legs/state",
            "/arm/state",
            "/imu",
            "/legs/command",
            "/arm/command",
            "/policy",
            "/event",
        ):
            self._channels[topic] = self._writer.register_channel(topic, "json", schema, {})
        self._thread = threading.Thread(target=self._loop, name="mcap", daemon=True)
        self._thread.start()
        return True

    def add(self, topic, payload):
        if not self.enabled or self._thread is None:  # before start() nothing drains the queue
            return
        try:
            self._queue.put_nowait((topic, time.time_ns(), json.dumps(payload)))
        except queue.Full:
            self._dropped += 1

    def event(self, kind, **fields):
        self.add("/event", {"t": time.monotonic(), "kind": kind, **fields})

    def _loop(self):
        while True:
            item = self._queue.get()
            if item is None:
                return
            topic, stamp, text = item
            try:
                self._writer.add_message(self._channels[topic], stamp, text.encode(), stamp)
            except Exception as exc:  # noqa: BLE001 - a disk error must not stop control
                self.reason = f"mcap 写入失败：{exc}"
                self.enabled = False
                return

    def close(self):
        if not self.enabled and self._thread is None:
            return
        if self._dropped:
            self.add("/event", {"t": time.monotonic(), "kind": "dropped", "samples": self._dropped})
        self._queue.put(None)
        if self._thread is not None:
            self._thread.join(timeout=5.0)
        try:
            if self._writer is not None:  # start() may have failed before the writer existed
                self._writer.finish()
        finally:
            if self._file is not None:
                self._file.close()
        self.enabled = False
