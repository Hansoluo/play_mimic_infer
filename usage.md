# play_mimic_infer 使用说明

Go2 + Airbot Play 全身控制策略（C2-bow `00250`）的真机部署包，安装到 Go2 NX 主控板，SSH 终端命令行运行。

## 前置条件

- 目标机：Go2 NX，Ubuntu 20.04 / aarch64 / glibc 2.31。
- Python 3.12 运行时。本包不携带解释器，按以下顺序查找：
  1. `PLAY_MIMIC_INFER_PYTHON` 环境变量；
  2. `/home/unitree/miniconda3/envs/pmi/bin/python`；
  3. `/opt/play_mimic_infer/python/bin/python3`、`/usr/local/bin/python3.12`、`/usr/bin/python3.12`。
- 依赖 wheel 在 `/opt/play_mimic_infer/wheels/`，装入所用环境：

```bash
play_mimic_infer --version
pip install /opt/play_mimic_infer/wheels/*.whl   # 用对应的 python3.12 -m pip
```

- 网络：Go2 内部网 `eth0`（`192.168.123.x`），脚本默认用它初始化 DDS。
- CAN：`can0` 已 up。Go2 NX 上它是 slcan 接口，由 `slcand -s8`（1 Mbit/s）建立，`ip -details` 不显示位率属正常，不需要也不能用 `ip link set ... bitrate` 配置。空闲时总线上没有报文也是正常的，电机只在被查询时回包。

## 命令

```bash
play_mimic_infer version                       # 或 --version
play_mimic_infer stop                          # 停止正在运行的 run（SIGINT，阻尼停机）
play_mimic_infer check --net eth0            # 只读自检：不使能电机，不发 LowCmd
play_mimic_infer check --net eth0 --require-arm
play_mimic_infer run --net eth0 --can can0   # 键盘控制（装了臂）
play_mimic_infer run --net eth0 --legs-only  # 仅未装臂的台架测试
play_mimic_infer web --net eth0 --can can0   # 浏览器 web 控制台（真机 + MuJoCo 双视图）
play_mimic_infer report ~/play_mimic_infer_logs/<时间>    # 主频 · 峰峰 · dq 噪声 · 延迟
play_mimic_infer replay ~/play_mimic_infer_logs/<时间>    # 网页回放，浏览器打开 :8080
```

`run` 默认把 100 Hz 关节与 50 Hz 策略数据写到运行目录的 `run.mcap`。`report` 在板上就能跑；`replay` 启动后直接打印可访问的局域网地址（如 `http://192.168.123.18:8080/`），在 NX 或同一局域网的电脑上打开，拖动画面旋转，滚轮缩放，下方选关节看 q 与 dq 曲线。

复测一次振荡的流程：站好并使能后，让末端下探到底、不动几秒，`Ctrl-C` 退出；然后 `play_mimic_infer report <运行目录>`，看臂各关节的主频、dq 标准差、5–50 Hz 速度噪声和指令→反馈延迟。这三个数是下一步改观测还是改增益的依据。

`stop` 可以在另一个 SSH 会话里执行：它找到 `run` 或 `web` 进程后先发 `SIGINT`（与 `Ctrl-C` 相同，只阻尼停机），10 秒未退出再发 `SIGTERM`；没有运行中的进程时返回 1。运行中误按 `Ctrl-Z`（挂起）也会让腿停止收到指令，请用 `stop` 而不是 `kill`。

装了机械臂时不要加 `--legs-only`：臂不会上电伺服，观测里的臂姿态是标称值，腿会抖。臂连不上时程序会拒绝运行并提示原因。

`check` 逐项输出 JSON，任一项失败返回非零。臂不可用不算失败，除非加 `--require-arm`。

## 运行时的状态机

1. 让 Unitree 运动服务把机器人趴下（`StandDown`），等腿停稳后释放运动服务，腿进入阻尼，记录此时的腿姿态。**启动前让机器人在平地上。**
2. 第一次按 `Enter`：2 秒斜坡到站立位（策略默认位），保持站立，策略未使能。
3. 第二次按 `Enter`：使能策略；`Space` 停止行走；`X` 停用（保持站立）。
4. `Q`：臂回默认位，腿回到第 1 步记录的趴卧姿态，阻尼。

安全门（任一触发立即退出，只阻尼、不下发位置）：状态超过 50 ms、机身倾角超过约 60°、遥控器 `Select` 键。

## 按键

| 键 | 作用 |
|---|---|
| `W` / `S` | 前进 / 后退（0.6 / 0.4 m/s），**按一次保持**，按反向键换向 |
| `A` / `D` | 左转 / 右转（0.6 rad/s），按一次保持 |
| `Space` | 停止行走（保持使能） |
| `I` / `K` | 末端目标前移 / 后移 |
| `J` / `L` | 末端目标左移 / 右移 |
| `U` / `O` | 末端目标上移 / 下移 |
| `G` | 末端目标回默认位 |
| `Enter` / `X` | 使能 / 停用 |
| `Q` | 退出 |

终端没有松键事件，所以方向键是锁存的：按一次一直走，直到按反向键或 `Space`。这不是为了方便，而是必需：策略只在连续行走时前进，每次起步到稳定前进大约要 1 秒；0.25–0.5 秒的短促指令会落在起步瞬态里（先退 1–2 cm），反复按就成了往后退。

起步前机械臂先回默认位并停稳（15 个策略周期），然后底盘才加速；这是训练约束，不是故障。

## web 控制台

```bash
play_mimic_infer web --net eth0 --can can0 [--host 0.0.0.0] [--port 8080] [--viser-port 18082]
```

启动后在 NX 上同时运行：50 Hz 推理循环、aiohttp 页面服务（默认 8080）、两个 Viser 实例
（真机 18082，仿真 18083，只绑 127.0.0.1，由页面同源反代 `/viser/`、`/viser-sim/`）、
MuJoCo 开环镜像与相机取帧线程。PC 浏览器打开终端打印的地址：

- `http://<NX-IP>:8080/`：控制页（布局沿用 microdog，去掉了建图/定位/导航与雷达/栅格图）
- `http://<NX-IP>:8080/infer`：推理可视化页，左右分屏「真机推理可视化」与「mujoco仿真推理可视化」

控制链路与本仓库一致：键控 → `Teleop`（机身速度指令 + G 系 TCP 目标）→ WBC 策略
（ONNX 18 维关节目标）→ `Go2Legs` / `AirbotServo`。机械臂末端只通过 WBC 策略驱动，没有 IK。
MuJoCo 仿真开环：每拍施加与真机相同的 18 维关节目标（含站立/收起斜坡的插值目标），不向策略
回灌观测；启动时与点「重置仿真」时以真机当前关节和 IMU 姿态初始化。

web 页面的状态机与按键（对照 `run`）：

| 操作 | 作用 |
|---|---|
| 页面「启动模型控制」/ 确认 | 阻尼 → 2 秒斜坡站立 → 保持站立并使能模型推理（对应 `run` 的站立 + 使能）；站立未使能时再点也会使能；使能后按钮为「锁定」，点击停用（保持站立） |
| 页面「站立」/ `Z` | 阻尼状态 → 2 秒斜坡到站立位，不使能（对应 `run` 的第一次 `Enter`） |
| 页面「卧倒」/ `C` | 安全收起：臂回默认位 → 保持站立 2 秒 → 腿 ramp 回启动姿态 → 阻尼，可再次站立 |
| `W` / `S` | 前进 / 后退（按住移动，松开或 `Space` 停止） |
| `Q` / `E` | 左转 / 右转（按住移动） |
| `A` / `D` | 左右平移：策略没有训练横向速度，页面置灰，不下发 |
| `I` / `K`、`J` / `L`、`U` / `O` | 末端目标 X ± / Y ± / Z ±（每次 5 cm） |
| `G` | 末端目标回默认位 |
| 页面「急停」 | 立即停机并锁存故障，只阻尼；确认「复位」后回到阻尼状态 |
| 页面「重置仿真」 | 用真机当前姿态重新初始化 MuJoCo 镜像 |

安全门（状态超过 50 ms、倾角超过约 60°、遥控器 `Select`、机械臂丢失）与 `run` 相同：
触发后进入锁存故障状态，只阻尼，确认「复位」后可重新站立。`C`（卧倒）与 `Q`（退出）不同，
不结束进程。`play_mimic_infer stop` 同样可以停止 `web`（按 `Ctrl-C`/SIGINT 的处理，只阻尼）。
同一时间只能有一个进程（`run` 或 `web`）驱动真机。

## 已知限制

- 机身高度由腿角估计（水平站姿 0.418 m，`check` 会打印实测值），不是直接测量；足端在软性地面或打滑时会有几毫米到 1 cm 的误差。
- 模型状态为 `diagnostic_only`、未批准部署。C2-bow `00250` 的仿真验收未全部通过（C0c 低目标夹爪碰地 13 条，unilab 9 条）；选它是因为俯身更明显：前方 0.57 m、离地 16 cm 的目标仿真俯身约 11°，C2-ground v4 `00500` 同一目标只有约 2°，要到贴地且前方 0.62 m 以外才俯身。
- 夹爪固定 0.07 m 张开，本版本没有开合键。
- 记录在 `~/play_mimic_infer_logs/<时间>/`（`trace.npz` 与 `meta.json`），可用 `--record` 指定。

## 回退

```bash
sudo dpkg -r play-mimic-infer    # 保留 /etc/play_mimic_infer
```
