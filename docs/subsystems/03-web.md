# Web 控制台与可视化

源码：`src/play_mimic_infer/web.py`、`web/`、`scene.py`、`camera.py`、`sim.py`、`viewer.py`。

## 服务

`web.py` 在 NX 上跑 aiohttp 单端口服务：控制页 `/`、推理可视化页 `/infer`、前向 RGB
`/frame`、状态 `/api/state`、仿真重置 `/api/reset_sim`、WebSocket `/ws`。两个 Viser 实例
（18082 真机、18083 仿真）只绑 127.0.0.1，由同源 `/viser/`、`/viser-sim/` 反代嵌入。

控制链路与终端一致：键控 → `Teleop` → 策略 → `Go2Legs` / `AirbotServo`。前端不下发关节
指令，只发键与生命周期命令。页面不内置录屏，屏幕录像使用系统工具（OBS Studio 等）。

## 可视化与镜像

`scene.py` 用 Viser 渲染真机与仿真的 URDF 网格；`camera.py` 以 ≤15 Hz 从 Go2 相机服务
取帧并缓存 JPEG。`sim.py` 是 MuJoCo 开环镜像：每 50 Hz 拍施加与真机相同的 18 维关节目标，
不向策略回灌观测；启动与「重置仿真」时以真机当前关节和 IMU 姿态初始化。数值设置沿用
训练仓库的收敛档，增益取自 `resources/config/motor.yaml`。

## 变更注意

- 页面操作必须复用 `Session` 的状态机与安全门，不能在前端另起控制路径。
- 改动 `/infer` 或 Viser 反代时同时验证真机与仿真两侧 iframe。
