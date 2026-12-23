# 策略与坐标系

源码：`src/play_mimic_infer/contract.py`、`policy.py`、`ground.py`、`kinematics.py`、`resources/model/`。

## 观测与动作契约

`contract.py` 是训练侧冻结的 76 维观测 / 18 维动作布局（`unilab_go2arm_obs76_act18_v1`），
索引从 0 开始、左闭右开。部署侧不得重排或重新归一化；ONNX 图内已包含观测标准化。
契约变化等于换模型，必须训练、部署、manifest 同步。

## 策略

`policy.py` 是严格单帧 ONNX 运行器：76 维观测进，18 维关节增量目标出，并校验 manifest
的身份与摘要。当前模型：

```
resources/model/actor_c2bow_00250_batched-20261201T122209Z-15dcb666.onnx
```

文件名对应训练策略标签 C2-bow `00250`（`snapshot: model-00250.pt`）与训练运行
`batched-20261201T122209Z-15dcb666`（导出目录 `export-model-00250`），日期取自运行 ID。
换模型时保持这个命名方式，并同步更新 `paths.DEFAULT_POLICY` 与 manifest。
模型状态为 `diagnostic_only`、`deployment_approved: false`，文档不得省略这一点。

## 坐标系与运动学

`ground.py` 定义地面系 G：原点在名义站高处的臂基座上方，只跟随机身水平位置与偏航。
策略在臂基座系取目标，而臂基座系随机身俯仰、横滚和下沉，所以每步做 `goal_to_armbase`
换算；真机倾角来自 IMU，机身高度由腿关节角估计（`LegKinematics.base_height`）。

`kinematics.py` 是从训练仓库移植的 URDF 正运动学，末端包含训练 site 偏移。部署侧不做 IK：
策略直接输出臂关节增量。任何换算公式的改动都必须有与训练侧同公式对比的测试。
