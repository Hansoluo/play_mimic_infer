"""Front RGB frames from the Go2 camera service, cached as JPEG for the control page."""

import io
import threading
import time


class Camera(threading.Thread):
    """Polls VideoClient.GetImageSample() at <=15 Hz; /frame serves the latest JPEG."""

    def __init__(self, period=1 / 15.0):
        super().__init__(name="camera", daemon=True)
        self.period = period
        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        self._frame = None
        self._stamp = 0.0
        self._seq = 0
        self.size = (0, 0)
        self.error = ""

    def stop(self):
        self._stop_event.set()

    def run(self):
        try:
            from unitree_sdk2py.go2.video.video_client import VideoClient

            client = VideoClient()
            client.SetTimeout(1.0)
            client.Init()
        except Exception as exc:  # noqa: BLE001 - the page simply shows RGB offline
            self.error = f"video client: {exc}"
            return
        while not self._stop_event.is_set():
            start = time.monotonic()
            try:
                code, data = client.GetImageSample()
                if code != 0:
                    raise ValueError(f"GetImageSample 返回 {code}")
                frame, size = decode_frame(bytes(data))
                with self._lock:
                    self._frame = frame
                    self._stamp = time.monotonic()
                    self._seq += 1
                    self.size = size
                    self.error = ""
            except Exception as exc:  # noqa: BLE001 - keep polling
                self.error = str(exc)
                self._stop_event.wait(0.25)
            self._stop_event.wait(max(0.0, start + self.period - time.monotonic()))

    def fresh(self, max_age=1.0):
        with self._lock:
            if self._frame is not None and time.monotonic() - self._stamp < max_age:
                return self._frame, self.size, self._seq
        return None

    def state(self):
        fresh = self.fresh()
        if fresh is None:
            return {"connected": False, "error": self.error or "无新鲜 RGB 帧"}
        _, size, seq = fresh
        return {"connected": True, "width": size[0], "height": size[1], "frames": seq}


def decode_frame(data):
    """Validate the sample and return (jpeg_bytes, (width, height))."""
    try:
        from PIL import Image

        with Image.open(io.BytesIO(data)) as img:
            img.load()
            if img.format != "JPEG":
                output = io.BytesIO()
                img.convert("RGB").save(output, "JPEG")
                data = output.getvalue()
            return data, img.size
    except ImportError:
        return data, jpeg_size(data)


def jpeg_size(data):
    """Width, height from JPEG SOF markers; (0, 0) if the data is not a JPEG."""
    if data[:2] != b"\xff\xd8":
        return (0, 0)
    i, n = 2, len(data)
    while i + 9 < n:
        if data[i] != 0xFF:
            i += 1
            continue
        marker = data[i + 1]
        if marker in (0xD8, 0xD9) or 0xD0 <= marker <= 0xD7:
            i += 2
            continue
        length = int.from_bytes(data[i + 2 : i + 4], "big")
        if 0xC0 <= marker <= 0xCF and marker not in (0xC4, 0xC8, 0xCC):
            height = int.from_bytes(data[i + 5 : i + 7], "big")
            width = int.from_bytes(data[i + 7 : i + 9], "big")
            return (width, height)
        i += 2 + length
    return (0, 0)
