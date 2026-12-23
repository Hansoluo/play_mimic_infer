<div align="center">
  <h1 align="center">play_mimic_infer</h1>
  <p align="center"><b>Whole-body policy deployment on Go2 + Airbot Play · Web console · MuJoCo mirror</b></p>
  <p align="center">
    <a href="README.md">中文</a> | <a>English</a>
  </p>
  <p align="center">
    <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache--2.0-blue.svg" alt="License"></a>
    <a href="#demo"><img src="https://img.shields.io/badge/Robot-Go2%20%2B%20Airbot%20Play-black" alt="Robot"></a>
    <a href="#quick-start"><img src="https://img.shields.io/badge/Python-3.12-2E8B57" alt="Python"></a>
    <a href="#web-ui"><img src="https://img.shields.io/badge/Web-Console-6A5ACD" alt="Web Console"></a>
  </p>
</div>

This repository deploys the C2-bow `00250` whole-body policy (trained with play_supermimic) to a
Unitree Go2 equipped with an Airbot Play arm. It runs inference at 50 Hz, drives 12 leg joints and
6 arm joints from the same policy step, and offers two entry points: terminal keyboard (`run`) and
a browser web console (`web`). A MuJoCo open-loop mirror runs on the NX alongside the real robot for
side-by-side visualization.

This repository covers real-robot I/O, safety gates, timing, observation frame conversion, recording
and replay, and packaging/installation. Model files keep the training run ID for traceability.

<a id="demo"></a>

## 1. Video demo

[![Web console demo](resources/images/demo-preview.webp)](resources/videos/go2_play_wbc.mp4)

Click the preview to play: [`resources/videos/go2_play_wbc.mp4`](resources/videos/go2_play_wbc.mp4).
The video is a screen recording of the real robot and the web console, showing standing up, enabling
the policy, base motion and arm end-effector control.

<a id="web-ui"></a>

## 2. Web console

The PC only needs a browser; both the page and the service run on the Go2 NX (single port 8080).
The left side shows the real-robot URDF and the MuJoCo mirror; the right side has body/arm controls
and the operation log:

![Web console](resources/images/web-console-control.webp)

![Bowing and end-effector control](resources/images/web-console-bow.webp)

- **Top bar**: connection state, policy phase (damped / standing / enabled), battery, RGB resolution,
  reset, emergency stop and start/exit policy control.
- **Real-robot view**: Viser renders the Go2 + Airbot URDF and follows real joint and IMU state. The
  `/infer` page splits the view into real robot and MuJoCo mirror.
- **Forward RGB**: live Go2 camera frames (≤15 Hz).
- **Base motion**: `Q/E` yaw, `W/S` forward/backward, hold to move; `Z` stand, `C` safe stow,
  `Space` stop. Lateral strafe is not trained and stays disabled.
- **Arm control**: end-effector targets X±/Y±/Z± (5 cm per press) and `G` home. Motion goes through
  the WBC policy; no IK is used.
- **Safety**: stale state, excessive tilt, the remote `Select` button and arm disconnection latch a
  fault; emergency stop damps only. Standing up again requires an explicit reset.

## 3. Highlights

1. **Validated on hardware**: 50 Hz control loop, deadline timing and fault latching verified on the
   real robot.
2. **Web + simulation side by side**: the browser console and the MuJoCo mirror share the same policy
   output, making policy/hardware differences easy to spot.
3. **Traceable model**: the model filename carries the training run ID and iteration; the manifest
   records the observation/action contract and checksums.
4. **Offline reproducible**: dependency wheels ship with the repository and the delivery package, so
   building and installing need no network.
5. **Diagnosable**: 100 Hz MCAP recording, `report` (frequency, peak-to-peak, latency) and web replay.

<a id="quick-start"></a>

## 4. Quick start

### 4.1 Install on the Go2 NX (recommended)

Target: Go2 NX, Ubuntu 20.04 / aarch64 / glibc 2.31, Python 3.12 (conda env `pmi`).

```bash
# build machine
just zip arm64
scp dist/arm64/play_mimic_infer_v0.1.1_*.zip go2:~/

# Go2 NX
unzip play_mimic_infer_v0.1.1_*.zip
cd play_mimic_infer_v0.1.1_*
bash install.bash                  # sudo dpkg -i; keeps /etc/play_mimic_infer
play_mimic_infer --version
play_mimic_infer check --net eth0   # read-only self check, motors stay disabled
```

### 4.2 Build from source (full reproduction)

All dependencies are pinned in `packages/` (46 cp312 / aarch64 wheels); the model, URDF, meshes and
MJCF live in `resources/`. A clone can therefore build the same package without network access
(`uv sync` needs network to install developer tools, `just zip arm64` uses only the committed wheels).

```bash
git clone <this repo> && cd play_mimic_infer
uv sync                 # development / test dependencies
just ci                 # ruff check/format + pytest
just zip arm64          # dist/arm64/play_mimic_infer_v<version>_<timestamp>.zip
```

Build host requirements: Python ≥ 3.8, `just`, and `dpkg-deb` (Ubuntu/Debian). The deb bundles arm64
wheels and static resources; `dpkg-deb` can build the arm64 package on an x86 host. The ZIP root
contains exactly: the deb, `install.bash`, `使用说明.md` (usage), `更新说明.md` (changelog) and
`manifest.json`.

### 4.3 Run

```bash
play_mimic_infer check --net eth0            # read-only self check
play_mimic_infer run --net eth0 --can can0   # terminal keyboard control
play_mimic_infer web --net eth0 --can can0   # web console at http://<NX-IP>:8080/
play_mimic_infer report <run-dir>             # frequency, peak-to-peak, dq noise, latency
play_mimic_infer replay <run-dir>             # web replay
```

See [usage.md](usage.md) for all options, the state machine and key bindings; see
[changelog.md](changelog.md) for release notes.

## 5. Repository layout

```
src/play_mimic_infer/   inference, control core, web service, recording/replay
web/                    static files for the control page / and the /infer page
resources/              model, URDF, MJCF, meshes, configs, demo video and screenshots
packages/               cp312/aarch64 wheels shipped with the package (offline install)
vendor/unitree_sdk2py/  Go2 DDS client
package/                deb control files, installer and launcher
scripts/                packaging and architecture diagram scripts
tests/                  control core, web layer and recording/diagnostic tests
docs/                   subsystem design documentation
```

## 6. Safety

This package drives real motors. Before use:

- Place the robot on flat ground, clear the area, keep the emergency stop at hand. Start with
  `check`, then validate on a bench with `run --legs-only`.
- Only one process (`run` or `web`) may drive the robot at a time; `play_mimic_infer stop` damps the
  robot from another SSH session.
- The model is `diagnostic_only` with `deployment_approved: false`; it is not a production-approved
  release.
- Any change to safety gates, control period or observation conversion must include real-robot
  evidence.

## 7. Documentation

- [usage.md](usage.md): installation, commands, state machine, key bindings and known limitations
- [changelog.md](changelog.md): release notes
- [docs/subsystems/README.md](docs/subsystems/README.md): subsystem design index (01–04)

## 8. License

Apache License 2.0, see [LICENSE](LICENSE). `vendor/unitree_sdk2py` follows its original license.
