[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# 平面间隙评分修复

2026-09-27 本地 M2 检查点，运行时源码：
`ab372490425894854f01b469e7fcdc02c7cbb171`。修复已复现的原生评分崩溃，并保留失败验收项；不代表 M2 稳定验收、工业安全验证或 Python/MTC 性能对照。

## 证据

| 独立组别 | 结果 | 边界 |
| --- | --- | --- |
| 旧原生崩溃 | 已复现 SIGSEGV | rc.8 原生服务；未提交的诊断调用方，指纹保留 |
| 实际平面测距服务 | 4/4 几何反例 | 半径 10 mm 球体：±50 mm 有间隙，±5 mm 穿透 |
| 精确 SDF Python 完整链规划 | 2/3 | 中央、负 Y 通过；正 Y 接近恢复失败 |
| 三轮评分证据 | 都有有限响应，无服务崩溃日志 | 分别记录 10/11/11 个已评分候选，不是可用性认证 |
| 早期缓存共享缺陷 | 0/3，全部保留 | 独立 `a7a99b6` 边界，不混算 |
| 启用评分的 RGB-D 物理回归 | 1/1 | 独立简化场景，127.7 mm 抬升、2.26 mm 放置误差 |
| 运行时软件 | 573 项通过 | 558 pytest、13 gtest、2 CTest 报告，零失败/跳过 |
| 安装后 ROS 图 | 通过 | 仅 synthetic 接线与遥测 |

完整规划的 Wilson 95% 区间为 **20.8–93.9%**，单轮物理回归为 **20.7–100%**。小样本不证明可靠性提高。中央场景所选候选障碍间隙仅 2.21 mm，不能据此推断真机安全。

## 修复与反例

[旧调用栈](crash_reproducer/launch.events.txt) 停在 libccd support、FCL GJK distance 和 MoveIt `distanceRobot`。修复只从**私有测距快照**移除无限平面，用真实球体、盒子、网格和连杆 padding/scale、附着体计算双侧间隙；原始 MoveIt 碰撞场景保留平面。未支持形状、混合平面/实体对象和条件平面许可失败关闭。

网格与平面相交时的负值是基于投影的重叠指标，不是任意非凸/不连通网格的精确穿透深度；门槛使用其符号，正分离距离按实际三角形测量。已安装的 FCL/libccd/MoveIt 包版本记录在[软件验证](software_validation.json)中。

[实际服务诊断](plane_controls/result.json) 对世界 Z 为 `-50/-5/+5/+50 mm`、半径 10 mm 的附着球体返回 `+40/-5/-5/+40 mm`。排序通道排除全部盒子后，仍测得 home 下真实地面间隙 `0.7199675 m`。未知关节被拒绝，后续调用仍有响应。临时测试体清理后，场景几何、ACM 与附着体不变，包括 MoveIt 解除附着时放回世界的副本。原有地面有效性和实际指关节碰撞反例也通过。

启用评分时，服务失联、无效值或最近碰撞体名称缺失会明确终止任务；虚拟指关节被显式传入评分请求。诊断前缀轨迹使用深拷贝，补充关节不能修改缓存执行轨迹。初始缓存缺陷和四轮开发诊断以独立目录、指纹保留。

四份正式/失败保留清单共 **504 个文件绑定**，已逐项核对对应 Git blob。崩溃前的调用方是未提交诊断增量，保留完整指纹，但不声称是干净整提交的性能对照基线。文本路径已脱敏；SDF 字节和原始结论保留。完整 ROS 日志仍在本地 `artifacts/runs/m2_clearance_crash_20260927`。

## 复现

ROS2 Jazzy 下构建并 source 两个包，使用新输出路径。

```bash
colcon build --symlink-install --packages-select panda_manipulation_cpp panda_manipulation
source install/setup.bash
python3 scripts/check_static_scene.py --scene-profile gazebo_world \
  --world artifacts/baselines/m2_virtual_joint_state_20260927/mtc_center/world.sdf \
  --check-clearance --check-virtual-fingers --timeout-s 90 \
  --output-dir artifacts/runs/plane_clearance_probe_new
python3 scripts/run_grasp_candidate_benchmark.py --trials 3 \
  --challenge-obstacles --full-pipeline-plan-only --validate-virtual-gripper \
  --initial-finger-position 0.024 --gripper-open-position 0.035 \
  --scene-profile gazebo_world --timeout-s 180 \
  --output-dir artifacts/runs/plane_clearance_planning_new
python3 scripts/run_gazebo_physics_benchmark.py --trials 1 --rgbd-perception \
  --grasp-candidate-prevalidation --timeout-s 180 \
  --csv artifacts/runs/scored_physical_new.csv \
  --markdown artifacts/runs/scored_physical_new.md \
  --log-dir artifacts/runs/scored_physical_new_logs
```

前两项检查不执行机器人运动，最后一项运行 Gazebo 接触动力学。可选 `--debug-clearance` 只给评分进程加 gdb 前缀，需本地已安装 gdb。

下一步：不放宽接触门槛，诊断正 Y 接近分支；统一 TCP、候选/接触策略、闭合/释放目标和规划预算后再开展受控重复/扰动框架对照。传感器驱动 MTC 候选与 MTC 物理控制器执行仍未完成。

[机器汇总](cohort_summary.json) · [规划报告](three_scenarios/planning_summary.md) · [物理报告](scored_physical_regression/scored_physical.md) · [ADR](../../../docs/adr/0002-planning-scene-clearance-scoring.zh-CN.md)
