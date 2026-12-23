# 子系统设计索引

改动任一子系统前先读它的页面，并核对链接到的源码；改完同步更新该页。

| 子系统 | 页面 | 源码 |
|---|---|---|
| 控制核与执行器 | [01-control.md](01-control.md) | `main.py`、`session.py`、`run.py`、`teleop.py`、`robot_io.py`、`arm_servo.py`、`check.py`、`stop.py` |
| 策略与坐标系 | [02-policy.md](02-policy.md) | `contract.py`、`policy.py`、`ground.py`、`kinematics.py`、`resources/model/` |
| Web 控制台与可视化 | [03-web.md](03-web.md) | `web.py`、`web/`、`scene.py`、`camera.py`、`sim.py`、`viewer.py` |
| 录制、诊断与安装 | [04-data.md](04-data.md) | `record.py`、`replay.py`、`report.py`、`paths.py`、`scripts/package.py`、`package/` |

![架构](diagrams/architecture.svg)

排障闭环（真机录制 → 仿真复现 → 部署修正）：

![诊断闭环](diagrams/diagnosis-loop.svg)

## 维护规则

- **先读后改**：文档与代码不一致时以代码为准，并在同一次改动里修正对应页面。
- **文档同步**：代码与子系统页放在同一个 PR/提交；新增子系统才新增编号页面，不按文件拆页。
- **语义变更说明**：PR 写清行为、接口、时序与安全影响。至少回答：76/18 契约、关节顺序与单位是否变化；50 Hz 截止期是否受影响；安全门与故障锁存是否变化；真机与仿真分别如何验证。
- **评审**：契约或安全相关改动必须附测试或真机记录；纯文档改动也要对照源文件。
