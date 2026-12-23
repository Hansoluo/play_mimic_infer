<div align="center">
  <h1 align="center">play_mimic_infer</h1>
  <p align="center"><b>Go2 + Airbot Play 全身控制策略真机部署 · Web 控制台 · MuJoCo 镜像</b></p>
  <p align="center">
    <a>中文</a> | <a href="README_en.md">English</a>
  </p>
  <p align="center">
    <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache--2.0-blue.svg" alt="License"></a>
    <a href="#demo"><img src="https://img.shields.io/badge/Robot-Go2%20%2B%20Airbot%20Play-black" alt="Robot"></a>
    <a href="#quick-start"><img src="https://img.shields.io/badge/Python-3.12-2E8B57" alt="Python"></a>
    <a href="#web-ui"><img src="https://img.shields.io/badge/Web-Console-6A5ACD" alt="Web Console"></a>
  </p>
</div>

本仓库把训练侧（play_supermimic）的 C2-bow `00250` 全身控制策略部署到 Unitree Go2 + Airbot Play
机械臂：50 Hz 推理，同时驱动 12 个腿关节与 6 个臂关节，提供终端键盘（`run`）和浏览器 Web
控制台（`web`）两种入口，并在 NX 上同步跑一个 MuJoCo 开环镜像做对照可视化。

本仓库负责真机 I/O、安全门、时序、观测换算、录制回放与打包安装；模型文件保留训练运行 ID，
便于版本追溯。

<a id="demo"></a>

## 1. 视频演示

[![Web 控制台演示](resources/images/demo-preview.webp)](resources/videos/go2_play_wbc.mp4)

点击预览图播放：[`resources/videos/go2_play_wbc.mp4`](resources/videos/go2_play_wbc.mp4)。
视频为真机 + Web 控制台录屏，演示站立、使能、机身移动与机械臂末端控制。

<a id="web-ui"></a>

## 2. Web 控制台

PC 只开浏览器，页面与服务都跑在 Go2 NX 上（单端口 8080）。左侧是真机 URDF 与 MuJoCo 镜像，
右侧是机身/机械臂控制与操作日志：

![Web 控制台](resources/images/web-console-control.webp)

![俯身与末端控制](resources/images/web-console-bow.webp)

- **顶部状态**：连接状态、策略阶段（未站立 / 站立 / 已使能）、电量、RGB 分辨率、复位、
  急停、启动模型控制。
- **真机视图**：Viser 渲染的 Go2 + Airbot URDF，跟随真机关节与 IMU；`/infer` 页面可左右分屏
  对照真机与 MuJoCo 镜像。
- **前向 RGB**：Go2 相机实时画面（≤15 Hz）。
- **机身移动**：`Q/E` 转向、`W/S` 前进后退，按住移动；`Z` 站立、`C` 安全收起；`Space` 停止。
  横向平移策略未训练，置灰。
- **机械臂控制**：末端目标 X±/Y±/Z±（每次 5 cm）与 `G` 回位，经 WBC 策略驱动，不做 IK。
- **安全**：状态超龄、倾角过大、遥控器 `Select`、机械臂掉线都会触发锁存故障；「急停」立即
  只阻尼，确认「复位」后才可再站立。

## 3. 亮点

1. **真机验证**：50 Hz 控制循环、截止期与故障锁存在真机上验证。
2. **Web + 仿真对照**：浏览器控制台与 MuJoCo 开环镜像同源显示，便于判断策略与真机差异。
3. **可追溯模型**：模型名带训练运行 ID 与迭代号，manifest 记录契约与摘要。
4. **离线可复现**：依赖 wheel 随仓库/交付包下发，构建与安装不需要联网。
5. **可诊断**：100 Hz MCAP 录制 + `report` 主频/峰峰/延迟分析 + 网页回放。

<a id="quick-start"></a>

## 4. 快速开始

### 4.1 安装到 Go2 NX（推荐）

目标机：Go2 NX，Ubuntu 20.04 / aarch64 / glibc 2.31，Python 3.12（conda 环境 `pmi`）。

```bash
# 构建机
just zip arm64
scp dist/arm64/play_mimic_infer_v0.1.1_*.zip go2:~/

# Go2 NX
unzip play_mimic_infer_v0.1.1_*.zip
cd play_mimic_infer_v0.1.1_*
bash install.bash                  # sudo dpkg -i，保留 /etc/play_mimic_infer
play_mimic_infer --version
play_mimic_infer check --net eth0   # 只读自检，不使能电机
```

### 4.2 从源码构建（完全复现）

依赖已固定在 `packages/`（cp312 / aarch64 wheel，共 46 个），模型、URDF、meshes、MJCF 均在
`resources/`，克隆后无需联网即可打出与发布版一致的包（`uv sync` 安装开发依赖时需要网络，
`just zip arm64` 只用仓库内 wheel）。

```bash
git clone <this repo> && cd play_mimic_infer
uv sync                 # 开发/测试依赖
just ci                 # ruff check/format + pytest
just zip arm64          # 产出 dist/arm64/play_mimic_infer_v<版本>_<时间戳>.zip
```

构建机要求：Python ≥ 3.8、`just`、`dpkg-deb`（Ubuntu/Debian）。deb 内含 arm64 wheel 与静态
资源，`dpkg-deb` 可在 x86 构建机上打出 arm64 包。ZIP 根目录恰好包含：deb、`install.bash`、
`使用说明.md`、`更新说明.md`、`manifest.json`。

### 4.3 运行

```bash
play_mimic_infer check --net eth0            # 只读自检
play_mimic_infer run --net eth0 --can can0   # 终端键盘控制
play_mimic_infer web --net eth0 --can can0   # 浏览器控制台 http://<NX-IP>:8080/
play_mimic_infer report <运行目录>            # 主频、峰峰、dq 噪声、延迟
play_mimic_infer replay <运行目录>            # 网页回放
```

完整参数、状态机与按键见 [usage.md](usage.md)；版本变化见 [changelog.md](changelog.md)。

## 5. 仓库结构

```
src/play_mimic_infer/   推理、控制核、Web 服务、录制回放
web/                    控制页 / 与推理可视化页 /infer 的静态文件
resources/              模型、URDF、MJCF、meshes、配置、演示视频与截图
packages/               随包下发的 cp312/aarch64 wheel（离线安装）
vendor/unitree_sdk2py/  Go2 DDS 客户端
package/                deb 控制文件、安装脚本与启动器
scripts/                打包与架构图生成脚本
tests/                  控制核、Web 层与录制诊断测试
docs/                   子系统设计文档
```

## 6. 安全

这是真机部署包，会驱动真实电机。使用前确认：

- 机器人放在平地，周围无人，急停可用；先跑 `check`，再用 `run --legs-only` 做台架验证。
- 同一时间只允许一个进程（`run` 或 `web`）驱动真机；`play_mimic_infer stop` 可从另一 SSH
  会话阻尼停机。
- 模型状态是 `diagnostic_only`、`deployment_approved: false`，不是量产批准版本。
- 任何修改安全门、控制周期或观测换算的改动都必须附真机记录。

## 7. 文档

- [usage.md](usage.md)：安装、命令、状态机、按键与已知限制
- [changelog.md](changelog.md)：版本更新说明
- [docs/subsystems/README.md](docs/subsystems/README.md)：子系统设计索引（01–04）

## 8. License

Apache License 2.0，见 [LICENSE](LICENSE)。`vendor/unitree_sdk2py` 遵循其原始许可证。
