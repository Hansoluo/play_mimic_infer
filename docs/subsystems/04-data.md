# 录制、诊断与安装

源码：`src/play_mimic_infer/record.py`、`replay.py`、`report.py`、`paths.py`、`scripts/package.py`、`package/`。

## 录制

`record.py` 以 100 Hz 采关节、50 Hz 记策略行（观测、动作、目标、命令）与事件，写
`run.mcap`。写线程使用有界队列：满队列丢弃样本并计数，主循环不等磁盘。样本带收到状态的
单调时戳，因为指令→反馈延迟本身就是这份数据要量的量。

## 诊断与回放

`report.py` 从运行目录给出主频、峰峰、dq 噪声与延迟；`replay.py` 提供网页回放。
`viewer.py` 在 PC 上用 Viser 渲染网格，NX 上回落到单页 canvas。

## 安装与打包

`paths.py` 统一资源路径：安装后 `/opt/play_mimic_infer/`，现场配置
`/etc/play_mimic_infer/`，可用环境变量覆盖。`scripts/package.py` 产出
`dist/arm64/play_mimic_infer_v<版本>_<时间戳>.zip`，ZIP 根目录恰好包含 deb、`install.bash`、
`使用说明.md`、`更新说明.md` 与 `manifest.json`；`package/install.bash` 保留现场配置，
不启停平台服务。

## 变更注意

- 改 deb 布局或安装脚本时，重新核验 ZIP 根目录与五个文件：deb、`install.bash`、`使用说明.md`、`更新说明.md`、`manifest.json`。
- `manifest.json` 记录源码身份与模型摘要，换模型或改打包内容时一并更新。
