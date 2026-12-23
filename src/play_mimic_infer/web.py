"""Web console: aiohttp server + Viser proxies + camera + MuJoCo mirror for `web`.

Served from the NX on one HTTP port; the PC browser opens
  http://<nx-ip>:<port>/        control page (microdog layout, trimmed)
  http://<nx-ip>:<port>/infer   read-only split view: real URDF | MuJoCo mirror
with the two Viser servers proxied same-origin under /viser/ and /viser-sim/.

The 50 Hz loop runs in a worker thread (`Session.loop(WebSource)`); the aiohttp event loop,
the Viser update thread, the MuJoCo stepper and the camera thread stay off the 20 ms budget.
"""

import asyncio
import json
import signal
import sys
import threading
import time
import traceback
from pathlib import Path

from aiohttp import ClientSession, ClientTimeout, WSMsgType, web

from . import paths
from .camera import Camera
from .scene import SIM_COLOR, RobotScene
from .session import PHASE_DAMPED, PHASE_FAULT, Session
from .sim import SimThread
from .teleop import Intent, intent_from_key

# Browser keys follow microdog's board page. The policy takes a base command (vx, wz) and
# a 3-D TCP goal only: no lateral velocity (A/D) and no wrist rotation are forwarded.
KEY_ALIASES = {"Q": "A", "E": "D"}  # microdog turn-left/right -> Teleop's yaw keys
CHASSIS = ("W", "S", "Q", "E")
ARM = ("I", "K", "J", "L", "U", "O")
HOLD_S = 0.30  # deadman for held chassis keys; the page refreshes every ~90 ms


class WebSource:
    """Thread-safe command source filled by the aiohttp handlers and polled by Session.loop."""

    can_reset = True

    def __init__(self, controls):
        self.key_hold_s = float(controls["key_hold_s"])
        self._lock = threading.Lock()
        self._held = None
        self._held_until = 0.0
        self._teleop = set()  # Teleop events: enable / stop / disable / home
        self._lifecycle = []  # stand / down / estop / clear_fault / quit / interrupt

    def push(self, event):
        with self._lock:
            self._lifecycle.append(event)

    def push_teleop(self, event):
        with self._lock:
            self._teleop.add(event)

    def key(self, name, down):
        with self._lock:
            now = time.monotonic()
            if name in CHASSIS:
                if down:
                    self._held = KEY_ALIASES.get(name, name)
                    self._held_until = now + HOLD_S
                else:
                    self._held = None
                    self._held_until = 0.0
                    self._teleop.add("stop")
            elif name in ARM:
                if down:
                    self._held = name
                    self._held_until = now + self.key_hold_s
            elif name == "G":
                if down:
                    self._teleop.add("home")
            elif name == "SPACE":
                if down:
                    self._teleop.add("stop")
            elif name == "Z":
                if down:
                    self._lifecycle.append("stand")
            elif name == "C":
                if down:
                    self._lifecycle.append("down")
            else:
                raise ValueError(f"未知按键：{name}")

    def poll(self, now, phase):
        with self._lock:
            lifecycle = self._lifecycle
            self._lifecycle = []
            teleop = self._teleop
            self._teleop = set()
            active = self._held if now <= self._held_until else None
            if active is None:
                self._held = None
        if phase == PHASE_DAMPED:
            allowed = {"stand", "start", "quit", "interrupt"}
            return Intent(), set(lifecycle) & allowed
        if phase == PHASE_FAULT:
            allowed = {"clear_fault", "quit", "interrupt"}
            return Intent(), set(lifecycle) & allowed
        base = intent_from_key(active) if active else intent_from_key("NONE")
        intent = Intent(base.chassis, base.tcp, frozenset(set(base.events) | teleop))
        return intent, set(lifecycle)


class Console:
    """Everything the browser talks to: session state, sim, camera and the two scenes."""

    def __init__(self, args, session, source, sim, camera, real_scene, sim_scene):
        self.args = args
        self.session = session
        self.source = source
        self.sim = sim
        self.camera = camera
        self.real_scene = real_scene
        self.sim_scene = sim_scene
        self._stop = threading.Event()
        self.viz_error = ""

    # ---- state -------------------------------------------------------------------------
    def snapshot(self):
        state = self.session.status()
        legs = self.session.legs
        state["battery"] = legs.battery() if legs is not None else None
        state["sim"] = self.sim.status()
        state["camera"] = self.camera.state()
        controls = self.session.controls
        state["limits"] = {
            "linear": float(controls["forward_speed"]),
            "angular": float(controls["yaw_speed"]),
            "arm_step_m": float(controls["tcp_speed"]) * float(controls["key_hold_s"]),
        }
        state["warnings"] = [
            message
            for message in (
                self.viz_error,
                self.real_scene.error,
                self.sim_scene.error,
                self.sim.error,
            )
            if message
        ]
        return state

    # ---- commands ----------------------------------------------------------------------
    def command(self, cmd, args):
        if cmd == "key":
            self.source.key(str(args.get("name", "")), bool(args.get("down")))
            return {}
        if cmd == "stand":
            self.source.push("stand")
            return {}
        if cmd == "down":
            self.source.push("down")
            return {}
        if cmd == "start":
            if args.get("confirm") is not True:
                raise ValueError("启动模型控制需要确认")
            self.source.push("start")
            return {}
        if cmd == "enable":
            if args.get("confirm") is not True:
                raise ValueError("启用需要确认")
            self.source.push_teleop("enable")
            return {}
        if cmd == "disable":
            self.source.push_teleop("disable")
            return {}
        if cmd == "estop":
            self.source.push("estop")
            return {}
        if cmd == "clear_fault":
            if args.get("confirm") is not True:
                raise ValueError("解除故障需要确认")
            self.source.push("clear_fault")
            return {}
        if cmd == "reset_sim":
            self.reset_sim()
            return {}
        if cmd == "quit":
            self.source.push("quit")
            return {}
        raise ValueError(f"不支持的操作：{cmd}")

    def reset_sim(self):
        """Re-seed the MuJoCo mirror from the robot's measured pose (joints, IMU quat, height)."""
        q, quat, _, height = self.session.real_pose()
        base_z = min(0.6, max(0.04, float(height)))
        self.sim.request_reset(q, quat, base_z)

    # ---- background updates ------------------------------------------------------------
    def viz_loop(self):
        """Push the real pose and the MuJoCo pose into the two Viser scenes at ~16 Hz."""
        while not self._stop.is_set():
            try:
                q, quat, _, height = self.session.real_pose()
                self.real_scene.update(q, quat, (0.0, 0.0, max(0.0, float(height))))
                base_pos, base_quat, sim_q, _ = self.sim.pose
                self.sim_scene.update(sim_q, base_quat, base_pos)
                self.viz_error = ""
            except Exception as exc:  # noqa: BLE001 - keep the scenes alive
                self.viz_error = f"viz: {exc}"
            self._stop.wait(0.06)

    def stop(self):
        self._stop.set()


def _add_viser_proxy(app, prefix, port):
    """Same-origin proxy: HTTP and the WebSocket relay for one local Viser server."""
    local = f"http://127.0.0.1:{port}"
    holder = {}

    async def proxy(request):
        client = holder.get("client")
        if client is None:
            raise web.HTTPServiceUnavailable(text="viser proxy not ready")
        url = local + request.path[len(prefix) :]
        async with client.get(url, allow_redirects=False) as resp:
            headers = {
                key: resp.headers[key]
                for key in ("Content-Type", "X-Frame", "Last-Modified")
                if key in resp.headers
            }
            return web.Response(body=await resp.read(), status=resp.status, headers=headers)

    async def visor(request):
        client = holder.get("client")
        if client is None:
            raise web.HTTPServiceUnavailable(text="viser proxy not ready")
        protocols = [p for p in request.headers.get("Sec-WebSocket-Protocol", "").split(", ") if p]
        async with client.ws_connect(
            local + "/", protocols=protocols or None, max_msg_size=0
        ) as upstream:
            downstream = web.WebSocketResponse(protocols=protocols or None, max_msg_size=2**20)
            await downstream.prepare(request)

            async def relay(source, sink):
                async for message in source:
                    if message.type == WSMsgType.BINARY:
                        await sink.send_bytes(message.data)
                    elif message.type == WSMsgType.TEXT:
                        await sink.send_str(message.data)
                    else:
                        break

            tasks = [
                asyncio.create_task(relay(upstream, downstream)),
                asyncio.create_task(relay(downstream, upstream)),
            ]
            try:
                await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            finally:
                for task in tasks:
                    task.cancel()
                await asyncio.gather(*tasks, return_exceptions=True)
                await downstream.close()
            return downstream

    app.router.add_get(prefix, visor)
    app.router.add_get(prefix + "/{path:.*}", proxy)

    async def lifecycle(app):
        holder["client"] = ClientSession(timeout=ClientTimeout(total=6))
        try:
            yield
        finally:
            await holder["client"].close()

    app.cleanup_ctx.append(lifecycle)


async def create_app(console, web_root=None):
    root = Path(web_root or paths.WEB).resolve()
    app = web.Application()

    async def index(_):
        return web.FileResponse(root / "index.html")

    async def infer(_):
        return web.FileResponse(root / "infer.html")

    async def static_file(request):
        target = (root / request.match_info.get("path", "")).resolve()
        if not str(target).startswith(str(root)) or not target.is_file():
            raise web.HTTPNotFound()
        return web.FileResponse(target, headers={"Cache-Control": "no-store"})

    async def frame(_):
        fresh = console.camera.fresh()
        if fresh is None:
            raise web.HTTPServiceUnavailable(text="无新鲜 RGB 帧")
        data, _, seq = fresh
        return web.Response(
            body=data,
            content_type="image/jpeg",
            headers={"Cache-Control": "no-store", "X-Frame": str(seq)},
        )

    async def api_state(_):
        return web.json_response(console.snapshot())

    async def api_reset_sim(_):
        try:
            console.reset_sim()
        except Exception as exc:  # noqa: BLE001 - report to the page
            return web.json_response({"ok": False, "message": str(exc)}, status=409)
        return web.json_response({"ok": True})

    async def ws_handler(request):
        ws = web.WebSocketResponse(heartbeat=30, max_msg_size=1 << 16)
        await ws.prepare(request)
        receive = asyncio.ensure_future(ws.receive())
        try:
            while not ws.closed:
                done, _ = await asyncio.wait({receive}, timeout=0.1)
                if receive in done:
                    message = receive.result()
                    if message.type == WSMsgType.TEXT:
                        payload, reply_id = None, None
                        try:
                            payload = json.loads(message.data)
                            reply_id = payload.get("id")
                            result = console.command(
                                str(payload.get("cmd", "")), payload.get("args") or {}
                            )
                            reply = {"id": reply_id, "ok": True, "result": result}
                        except Exception as exc:  # noqa: BLE001 - report to the page
                            reply = {"id": reply_id, "ok": False, "message": str(exc)}
                        await ws.send_json(reply)
                    elif message.type in (WSMsgType.CLOSE, WSMsgType.CLOSED, WSMsgType.ERROR):
                        break
                    receive = asyncio.ensure_future(ws.receive())
                await ws.send_json({"state": console.snapshot()})
        finally:
            receive.cancel()
        return ws

    app.router.add_get("/", index)
    app.router.add_get("/infer", infer)
    app.router.add_get("/static/{path:.*}", static_file)
    app.router.add_get("/frame", frame)
    app.router.add_get("/api/state", api_state)
    app.router.add_post("/api/reset_sim", api_reset_sim)
    app.router.add_get("/ws", ws_handler)
    _add_viser_proxy(app, "/viser", console.args.viser_port)
    _add_viser_proxy(app, "/viser-sim", console.args.viser_port + 1)
    return app


def _lan_ip():
    """Best-effort LAN address for the printed URL (NX gethostbyname gives 127.0.1.1)."""
    import socket

    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.connect(("8.8.8.8", 80))
        return probe.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        probe.close()


def run(args):
    session = Session(args)
    code = session.open()
    if code is not None:
        return code

    source = WebSource(session.controls)
    try:
        real_scene = RobotScene(args.viser_port, "play_mimic_infer-real")
        sim_scene = RobotScene(args.viser_port + 1, "play_mimic_infer-sim", color=SIM_COLOR)
    except Exception as exc:  # noqa: BLE001 - e.g. viser not installed
        print(
            f"错误：Viser 启动失败（{exc}）。确认 viser、yourdfpy、trimesh 已安装。",
            file=sys.stderr,
        )
        session.close("viser_failed", False)
        return 2

    sim = SimThread()
    camera = Camera()
    console = Console(args, session, source, sim, camera, real_scene, sim_scene)
    session.add_observer(sim.set_target)
    sim.start()
    camera.start()
    try:
        console.reset_sim()
    except Exception as exc:  # noqa: BLE001 - sim stays on the home keyframe
        print(f"[sim] 初始同步失败：{exc}", flush=True)
    threading.Thread(target=console.viz_loop, name="viz", daemon=True).start()

    loop_done = threading.Event()

    def policy_loop():
        fault, lower = None, False
        try:
            fault, lower = session.loop(source)
        except Exception:  # noqa: BLE001 - a loop crash must still damp the robot
            traceback.print_exc()
            fault = "loop_error"
        try:
            session.close(fault, lower)
        finally:
            loop_done.set()

    threading.Thread(target=policy_loop, name="policy", daemon=True).start()

    async def main():
        app = await create_app(console)
        runner = web.AppRunner(app, access_log=None)
        await runner.setup()
        site = web.TCPSite(runner, args.host, args.port)
        await site.start()
        print(
            f"[web] 控制页 http://{_lan_ip()}:{args.port}/    "
            f"推理可视化 http://{_lan_ip()}:{args.port}/infer",
            flush=True,
        )
        loop = asyncio.get_running_loop()
        for signum in (signal.SIGINT, signal.SIGTERM):
            try:
                loop.add_signal_handler(signum, source.push, "interrupt")
            except (NotImplementedError, RuntimeError):
                pass
        while not loop_done.is_set():
            await asyncio.sleep(0.1)
        await asyncio.sleep(1.0)  # let a connected page see the final state
        await runner.cleanup()

    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        source.push("interrupt")
        loop_done.wait(15.0)
    finally:
        console.stop()
        camera.stop()
        sim.stop()
        camera.join(timeout=1.5)
        sim.join(timeout=1.5)
        real_scene.stop()
        sim_scene.stop()
    return 0
