[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_grasp_candidates.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](shared_grasp_candidates.zh-CN.md)

# 共享抓取候选输入

2026-10-03 开发实现。`grasp_candidate_policy:=shared_palm_v1` 显式启用；所有既有
launch 仍默认 `legacy`。它补齐尚未完成的 Python/MTC 完整任务受控对比的一项
已知前置条件，不代表对比本身通过。

由一个 Python 几何模块生成明确的 `target_cube` 坐标系下 `panda_hand` 位姿：
8 个偏航角（0 到 315 度、间隔 45 度）、3 个俯仰族（0/-20/+20 度），手局部坐标
掌心到中心距离 0.115 m。MTC 通过 launch 参数读取同一组有序的 24 个七值位姿
及标识，`GeneratePose` 与 `ComputeIK` 直接使用，不另采样、不再叠加 TCP 旋转。
审计的接近终点必须在 1 mm/0.01 rad 内匹配共享目标，原生回读必须匹配输入数值。

Python 生成器将同一份物体坐标系数值与识别中心组合，发布全部 24 个候选及 RViz
PoseArray，实际预验证回调对完整集合逐一评估一次。标识、顺序、维度、位姿、
有限性或模式被篡改时拒绝。共享模式要求立即进行带载路径预检查，每候选一次，
禁止额外强制偏航/俯仰变换。不宣称既有恢复行为已经与 MTC 等价。

两边均使用**已知直立方块姿态先验和观测位置**，不是视觉观测的 6D 姿态。
共享 +/-20 度范围沿用既有 Python 俯仰界限，是新定义的共同实验集合，不是相对
MTC 既有五俯仰族的改善。共享模式不回退到旧集合。输入零/无效四元数和非有限
中心仍被拒绝，即使有效输入姿态随后会被先验替换。

预先声明的开发检查使用默认静态世界与 RRTConnect：已安装 ROS 发布/回读、
到物体中心 `[0.45,-0.08,0.041]` 的完整原生十动作规划、独立实测起点/RGB-D
MTC 物理 smoke 并要求严格原生关闭。每项失败均保留。软件测试不能证明运行
结果。四项采集已保存到开发证据归档。

首次已安装图检查正确发布 24 个候选，但 `ros2 run` 包装进程未正常退出，仍记录为
失败。改为直接管理已安装入口后，发布与正常退出检查通过，无残留进程。完整
原生十动作规划通过；独立实测起点/RGB-D Gazebo 物理 smoke 单次通过：实际抬升
0.100668 m、放置误差 0.000217 m、保持直立并实测回到 home，17 个节点全部正常
退出。这些独立检查不是可靠性批次，也不是 Python/MTC 受控对比。

规划/物理运行源码为 `729e10d`，修复图检查为 `ea6ddcf`。归档验证了 532 项源码
绑定，保留 524 个物体位姿样本。本次开发检查未采集运行前后的冻结二进制指纹，
因此**没有验证已安装二进制来源**；这是正式批次仍需补齐的前置条件。默认世界
直接转移未被阻挡，不能作为新增绕障证明。

采集前回归：1,283 项 Python 用例通过（53.22 秒），89 项 C++ 用例及另 9 项 CTest
包装检查通过，共 1,372 个独立用例、1,381 项检查。在已加载 Ubuntu/Jazzy 环境的
仓库根目录选择新输出复现。修复与归档后回归：1,309 项 Python 用例通过，耗时
55.23 秒。
再次运行 C++，89 项用例及另 9 项 CTest 包装检查通过，共 1,398 个独立用例、
1,407 项检查；既有 15 条发布记录和本地带注释标签核对通过。

```bash
python3 scripts/check_shared_grasp_graph.py --output artifacts/runs/shared_palm_graph_20261003
python3 scripts/run_mtc_plan_smoke.py --task-profile manipulation --scene-profile gazebo_world \
  --grasp-candidate-policy shared_palm_v1 --place-position 0.45 -0.08 0.041 \
  --timeout-s 90 --output-dir artifacts/runs/shared_palm_plan_20261003
python3 scripts/run_mtc_gazebo_smoke.py --native-services --require-clean-shutdown \
  --grasp-candidate-policy shared_palm_v1 --output-dir artifacts/runs/shared_palm_physics_20261003
```

图检查要求源码已提交。历史复现须使用记录的运行提交及匹配构建，不能使用后续
二进制。

尚未匹配：共享传感器快照、精确九变量关节反馈起点、规划/IK 预算和策略、接触
与释放语义、撤离距离、恢复、时间参数化、逐阶段及整体物理成功标准。因此本
输入实现不代表正式配对批次、固定候选消融、一般可靠性改善、干净安装、正式
门槛或新标签通过。MTC 每指张开到 0.035 m，Python 默认 0.04 m，接触策略仍未
匹配。下一步补齐这些差异后冻结完整任务对比协议。
