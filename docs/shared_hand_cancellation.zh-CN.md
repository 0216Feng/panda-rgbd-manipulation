[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_hand_cancellation.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](shared_hand_cancellation.zh-CN.md)

# 夹爪目标所有权与取消验证

[原生控制器协议](native_controller_cancellation.zh-CN.md)单独说明结果超时观察器与仍未完成的物理及故障门槛。

## 开发实验协议

此可选探针沿用 `shared_hand_execution_v1` 控制器波形和碰撞审计，不修改接触许可、容差或任务成功标准。新鲜反馈确认双指相对首次物理夹爪指令的实测起点均已移动至少 0.0005 m 后触发取消；运动触发等待最多两秒墙钟时间，采样周期 0.02 秒。该任务不得再发出后续机械臂或夹爪指令。任务和物理实验必须保持 **FAILED**，并保留原始注入失败原因。

取消观察要求五秒墙钟时间内获得成功的 CancelGoal 应答，且应答只包含所拥有目标的 UUID；再在五秒内获得 CANCELED 终态（状态码 5）。暂停仿真不能延长等待期限。取消未能确认时阻止新任务，必须由操作者重启；任务停止时仍在等待接受的目标也纳入这一保护。只有取消应答不能证明物理停稳。

独立、只读的 JointState 观察器从失败任务终态后采集一秒窗口，最多允许两秒。接收和仿真时间戳的最大年龄为 0.5 秒；末尾三个时间戳递增的样本需覆盖至少 0.2 秒，机械臂速度不超过 0.02 rad/s、手指速度不超过 0.002 m/s、机械臂位移不超过 0.001 rad、手指位移不超过 0.0001 m。双指相对实测指令起点均须移动至少 0.0001 m，避免初始静止状态冒充实际运动后的取消。观察器不发回 home、停止或其他运动指令。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select panda_manipulation
source install/setup.bash
python3 scripts/run_shared_hand_cancel_smoke.py --output-dir artifacts/runs/shared_hand_cancel_20261004
```

先提交源码；每次尝试使用新的输出目录。脚本绑定源码、配置和 world 哈希，保留原始日志并独立重算控制器与反馈门槛，要求原生后端整套 launch 正常退出。探针通过**不等于物理抓取成功**，也不是正式故障批次、硬件急停、持续安全认证或 Python/MTC 任务等价。原生侧取消 UUID 应答对齐、延迟接受与拒绝取消故障批次、完整任务/接触/快照对齐及 v1.1.0 正式验收仍待完成。采集证据前不宣称实验结果。

源码 `5c7287b` 的首次开发尝试在 UUID 验证环节失败：Jazzy 生成消息的 UUID 字段是 NumPy uint8 数组，而非内置整数列表。控制器应答取消并返回 CANCELED，但原始整轮失败结论保持不变。后续修复将经验证的整数字节转换为内置整数；浮点、布尔、越界字节、不同 UUID 和超时门槛仍按失败处理。

源码 `94c16bd` 的下一轮已确认 UUID 应答和取消终态，但未通过原有物理运动门槛：固定 0.2 秒墙钟触发时，双指尚未均移动 0.0001 m。这轮继续保留 FAILED。实测运动触发替换的是时间假设，不降低物理运动或停稳限制；缺少运动或目标在触发前完成仍失败，且不得继续机械臂动作。

`b63e084` 的实测触发后续验证通过目标所有权取消和独立停稳，同时保留预期任务失败。另行正常 RGB-D 抓取回归也通过。此前两次失败探针与这次独立正常抓取均在[开发归档](../artifacts/baselines/shared_hand_cancel_20261004/README.zh-CN.md)保留。不据此关闭正式故障或完整任务对比验收。
