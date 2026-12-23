# 控制核与执行器

源码：`src/play_mimic_infer/main.py`、`session.py`、`run.py`、`teleop.py`、`robot_io.py`、`arm_servo.py`、`check.py`、`stop.py`。

## 结构

`main.py` 只做参数解析与命令分发。`run`（终端键）和 `web`（浏览器）都构造 `Session`，
由 `Session.loop(source)` 跑唯一的 50 Hz 主循环；命令源只提供 `Intent` 与生命周期事件，
循环体、安全门、截止期与录包逻辑完全共用。`run.py` 保留旧模块的符号导出，仅为兼容测试与调用方。

`teleop.py` 是纯函数：按键 + 状态 → `Intent`（机身 `vx/wz`、G 系 TCP 目标、事件）。
底盘键锁存：按一次保持，反向键换向，`Space` 停止；`A/D` 横向平移未训练，web 页置灰。

## 执行器

`robot_io.py` 经 `unitree_sdk2py` 读写 Go2 腿，关节顺序按策略（FL、FR、RL、RR）映射到
Unitree 电机编号；`read_only()` 保证 `check` 从不向 `rt/lowcmd` 发布。`arm_servo.py` 以
100 Hz 线程跑 MIT 控制与在线变步长 LPF，50 Hz 主循环只推送关节目标；`pvt`（驱动位置环）
是默认，`mit` 下发训练 Kp/Kd。

## 安全门

状态超过 50 ms、倾角超过约 60°、遥控器 `Select`、机械臂丢失都会进入锁存故障：只阻尼、
不下发位置指令，确认「复位」后回到阻尼状态。循环目标是 20 ms，新增计算必须放到旁路线程。

`check` 是只读验收门：不使能电机、不初始化臂，无法证明的项报未验证。`stop` 从另一个
SSH 会话停 `run`/`web`：先 SIGINT（只阻尼停机），10 秒未退出再 SIGTERM。

## 变更注意

- 新按键必须同时落到终端与 web 键表，并写测试；改步长或速度要说明对训练域的影响。
- 任何让主循环超 20 ms 的改动都需要 `report` 的真机周期数据作为证据。
