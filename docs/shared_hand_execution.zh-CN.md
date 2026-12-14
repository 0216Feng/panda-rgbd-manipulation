[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_hand_execution.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](shared_hand_execution.zh-CN.md)

# 公共物理夹爪执行

2026-10-03 预声明开发协议。`shared_hand_execution_v1` 为显式开启的执行
策略，原有 legacy 与仅共享目标模式行为不变。不是正式配对验收协议。

| 输入或门槛 | 公共合同 |
| --- | --- |
| 目标 | 既有每个手指 35/24/35 mm 开/合/释放目标 |
| 波形 | 两个物理手指；0.1 秒的实测起点，2.1 秒的对称目标 |
| 导数/力矩 | 两点的相关数组均为空，既有有界 effort PID 继续控制 |
| 路径位置容差 | 显式每指 0.04 m，与既有控制器配置相同 |
| 目标位置/速度容差 | 显式每指 0.004 m / 0.02 m/s，与既有控制器门槛相同 |
| 目标时间宽限 | 显式 4 秒，与原生既有预算一致，区别于 Python 旧模式继承的 2 秒 |
| Action 等待 | 接受 5 秒、结果 15 秒；失败、拒绝或迟到结果不能转为成功 |
| 快照 | 九个有限的位置/速度，消息及接收年龄均不超过 0.5 秒 |
| 反馈时钟 | ROS 仿真时钟；Python 新模式启动文件显式选择，启动保护拒绝系统时钟模式 |
| 快照准入 | 最多等待 10 秒墙钟时间；过期、未来或移动中的反馈不能授权动作 |
| 静止反馈 | 机械臂速度不超过 0.02 rad/s，手指不超过 0.002 m/s |
| 碰撞检查 | 实测机械臂/手指快照，各手指独立插值，间隔不超过 1 mm，墙钟预算 5 秒 |
| 终点 | Action 正常成功且错误码为零，实测手指距目标不超过 0.004 m，最多等待 5 秒 |
| 手指命令重试 | 零次；不能把 aborted action 按终点或接触反馈转为成功 |

检查使用既有 MoveIt 碰撞场景，不修改接触许可。原生直接检查关节范围与
碰撞；Python 检查机械臂范围，并对每个样本调用整机 `GetStateValidity`。
发送前，两边均拒绝检查期间超过机械臂 0.001 rad / 手指 0.0001 m 的状态变化。
离散采样不等于连续物理碰撞证明。接触许可与任务级恢复仍部分不同，正式完整
任务对照前须继续统一。

超时后，Python 请求取消并忽略迟到成功；本合同不认证取消应答、取消终态或
正式安全停止批次。原生保留既有更严格的取消证据处理。
任务终止时也会取消当前待处理的夹爪动作。服务与动作回调绑定操作代次，已停止
或被替代的操作不能再发送命令、推进任务，或覆盖原有失败原因。
物理抬升与直立放置由独立测量判定，不能用夹爪 action 成功代替。

提交源码并完成 Release 重建后，在独立新世界运行：

```bash
python3 scripts/run_shared_hand_python_smoke.py --diagnose-execution-descent \
  --observe-attachment-readback --observe-home-feedback --require-clean-shutdown \
  --gripper-execution-policy shared_hand_execution_v1 \
  --output-dir artifacts/runs/shared_hand_execution_python_admission_20261003

python3 scripts/run_mtc_gazebo_smoke.py \
  --native-services --require-clean-shutdown --observe-home-feedback \
  --grasp-candidate-policy shared_palm_v1 --gripper-command-policy shared_hand_goals_v1 \
  --gripper-execution-policy shared_hand_execution_v1 \
  --output-dir artifacts/runs/shared_hand_execution_native_admission_20261003
```

保存实际命令、容差、实测起点/终点、碰撞检查、action 失败、独立物理和退出
结论。绑定源码的回读必须检查真实波形及控制器结果，不能只核对策略名称。
额外任务级恢复命令使三命令对照门槛失败，不从报告中隐去。
此前预算与失败记录不变，运行结果不混算，也不用于跨框架排名。

初始源码 `e13c267` 的两轮失败完整保留：Python 在夹爪命令前拒绝首个不合格
快照；原生完成物理任务，但回读错误地期待状态码 1，而本机
`rclcpp_action::ResultCode::SUCCEEDED` 是 4，且 Gazebo 需要强制退出。
两轮均不改标为通过。后续源码修正枚举映射，并显式匹配原生 10 秒快照准入
窗口，不接受更旧或移动中的反馈。后续运行使用独立的 `_admission` 输出目录，
不覆盖原记录。
该轮原生验证通过，包括完整退出；Python 在 10 秒内仍拒绝 500 个样本。
代码检查发现时钟域不一致：Python Gazebo 流水线此前用系统时间检查仿真时间戳。
下一次新模式启动修复显式选择仿真时间，并拒绝配置错误的启动；其独立检查使用
`_simclock` 目录。旧启动模式及反馈、物理阈值保持不变。

协议本身不是正式通过证据，[v1.1.0 正式门槛](releases/v1.1.0-acceptance.zh-CN.md)仍开放。

`_simclock` Python 后续检查现已通过三次严格夹爪命令、独立物理验证、67 次
附件回读、任务结束后 home 反馈及完整正常退出。两次通过及此前三次失败均在
[五轮归档](../artifacts/baselines/shared_hand_execution_20261003/README.zh-CN.md)保留。
文中命令对应不可覆盖的记录；复现时选择新输出目录。不据此声称完整任务匹配
或可靠性验收通过。

下一步[目标所有权取消协议](shared_hand_cancellation.zh-CN.md)增加有界 UUID
应答和取消终态观察，以及独立的取消后反馈探针。其任务失败不计为抓取成功，
也不混入已冻结的五轮归档。
