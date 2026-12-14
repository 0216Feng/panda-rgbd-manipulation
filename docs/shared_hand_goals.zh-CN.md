[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_hand_goals.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](shared_hand_goals.zh-CN.md)

# 共享夹爪目标策略

2026-10-03 开发。`gripper_command_policy:=shared_hand_goals_v1` 仅显式启用，要求
`grasp_candidate_policy:=shared_palm_v1`。既有默认仍为 `legacy`：Python 在 Gazebo
launch 中每指张开 0.04 m、闭合 0.022 m，先释放到 0.028 m 再张开。历史结果不变。

共享名义目标按初始张开、闭合、一次释放顺序为每指 **0.035 / 0.024 / 0.035 m**。
两个控制器均显式命令双指物理关节。Python 只跳过中间释放命令，后续释放等待、
触觉及物体移动检查保留。MTC 读取并验证同一目标向量，显式规划张开/释放目标，
审计终点。采集器检查实际原生命令顺序和双指终点，不只相信声明。Python 记录
实际发送的轨迹位置、时间和 action，保留每次重试。

本策略**尚未统一控制器动态及全部接触语义**：Python 使用两个只有位置的点，
目标时间 2.0 秒，goal tolerance 沿用控制器默认；MTC 扩展并重定时其插值轨迹，
显式给出 4 秒 goal tolerance。Python 保留实测终点/接触受限接受、触觉监督、
重试和释放等待；MTC 要求 action 成功并核对实测终点。这些差异不能归因于规划
框架。起始反馈、感知快照、IK/时间预算、机械臂重定时及完整任务标准仍待匹配。

预声明开发检查：先运行默认世界 RRTConnect 的实测起点/RGB-D MTC 单次物理
smoke，要求严格原生退出；再运行 fresh-world Python RGB-D 单次物理 smoke，
采用同一共享候选及夹爪目标。任何失败均保留，两项检查不是正式配对可靠性批次。
冻结 `706df8f` 的原生检查通过：抬升 0.100616 m、放置误差 0.001104 m，
实测返回 home，17 个进程正常退出，运行前后 Release 指纹一致；实际双指目标
为 35/24/35 mm。独立 Python 检查在两次 35 mm 释放命令后仍有左指接触，
触觉释放门槛失败，不是物理成功。两者恰好选中 `shared_palm_v1_pitch-20_yaw00`，
但这不代表预算、控制器动态或验收标准已经匹配。

诊断确认一个确定性放置输入错误：共享 `place_pose` 已是夹爪目标，Python
补偿却把其 XY 当成物体中心，重复应用倾斜掌心偏移，本例为 39.332 mm。
放置端点前瞻存在同一错误。修复让前瞻和执行均使用
`shared_grasp_contract.place_center` 的字面中心及显式高度，保留选中的夹爪
姿态，不改变 legacy 语义或候选字面值。缺失或非法协议失败关闭。这证明坐标
修复，不代表已证明所有残留接触的原因。预声明后续检查：修复提交并重建后，
在默认新世界运行一次 Python 检查；保留触觉/物理失败及所有原始检查，不改
安全、接触、路径比例或放置阈值。

`ef2745d` 的后续检查失败在第六段下降，路径比例 0.500，要求 0.980。
补偿为 0.216 mm，原始检查为 39.913 mm；未完成释放和 home。三项源码绑定
检查及两个失败均独立归档，
共复核 525 项 Git 文件绑定。在该检查点，实际拒绝路径的碰撞对尚未诊断。后续
[有界实时场景诊断](rejected_execution_descent.zh-CN.md)记录了错误附件旋转及桌面/载荷
接触；独立的[附件所有权修复 smoke](../artifacts/baselines/candidate_attachment_repair_20261003/README.zh-CN.md)
在不修改接触许可的情况下通过物理验证，但不代表受控对照或正式版门槛通过。

```bash
python3 scripts/run_mtc_gazebo_smoke.py --native-services --require-clean-shutdown \
  --grasp-candidate-policy shared_palm_v1 --gripper-command-policy shared_hand_goals_v1 \
  --output-dir artifacts/runs/shared_hand_native_20261003
python3 scripts/run_shared_hand_python_smoke.py \
  --output-dir artifacts/runs/shared_hand_python_20261003
# 放置修复提交并重建后：
python3 scripts/run_shared_hand_python_smoke.py \
  --output-dir artifacts/runs/shared_hand_python_place_fix_20261003
```

运行前须提交源码。共享原生采集记录运行前后的 Release 编译参数、目标文件及
已安装可执行文件哈希。这是本地构建来源证据，不是干净环境复现。Python 既有
benchmark 退出流程不能证明严格关闭，结果明确保留 `strict_shutdown_verified=false`。

这是[尚未完成的 v1.1.0 计划](releases/v1.1.0-acceptance.zh-CN.md)的一项前置条件，
不代表框架受控对照或正式物理/安全验收通过。
