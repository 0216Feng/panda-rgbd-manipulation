[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# MTC 静态 Gazebo 几何审计

范围：2026-09-27 的**仅规划**验证。本批不启动 Gazebo 物理仿真、控制器或相机，
也不产生物理抓取结果。冻结的 v1.0 物理证据仍为独立数据集。

## 同源码结果

14 次尝试使用同一运行源码指纹：
`8f9a46a6dcda5e7071ef1be0dd34c3d47510ced3384e6ff7f6c45d1d5d0a1645`。
[CSV](cohort.csv)、[汇总](cohort_summary.json)和每次尝试的结果、配置、
源码清单及脱敏日志均保留。

| 用例 | 次数 | 实际结果 | 原生规划耗时，均值 +/- 样本标准差 |
| --- | ---: | --- | ---: |
| 中央障碍 | 3 | 3 次完整规划审计通过 | 1.005 +/- 0.025 s |
| 正 Y 障碍 | 3 | 3 次完整规划审计通过 | 0.967 +/- 0.086 s |
| 负 Y 障碍 | 3 | 3 次完整规划审计通过 | 0.791 +/- 0.015 s |
| SDF 基线，既有 RGB-D 放置目标 | 1 | 完整规划审计通过 | 0.779 s |
| SDF 基线，不安全的旧默认放置目标 | 1 | 被放置 IK 正确拒绝 | 7.832 s |
| 旧简化操作场景 | 1 | 完整规划审计通过 | 0.493 s |
| 单目标 / 独立障碍回归 | 2 | 均通过 | 0.271 / 0.408 s |

因此是 13 个正例通过、1 个负例按预期失败，不是“14/14 抓放成功”。
9 次挑战场景共审计 5,957 个全机器人状态，所选分支的关节直线转运采样均**未被阻断**。
场景名称不能证明绕行；独立的旧 `barrier` 回归仍保留直线路径受阻测试。
每类重复 3 次只作为烟测门槛，不作为可靠性估计。耗时不含启动、模型加载与清理。

[软件门槛](software_validation.json)记录 489 个 pytest、5 个 gtest，另含 CTest
汇总：colcon 报告 495 项、零失败/跳过。[安装态节点结果](installed_graph_result.json)
另行检查合成位姿话题链与 C++ 轨迹观察节点，不代表物理执行。

## 已对齐的内容

- 导入 SDF 的 **collision** 几何，而不是渲染外观。9 个盒体涵盖桌面、4 条桌腿、
  底座、载荷、主障碍和停放的辅助障碍；1 个无限碰撞平面表示地面。
- 使用物理流水线的展开 Panda Xacro，固定 `world -> panda_link0` 高度 0.72 m。
  场景转换到 Panda 基坐标，唯一永久安装接触例外是底座与基连杆这一对。
- 原生节点回读 PlanningScene 已加载的形状尺寸与位姿；4 个跨越地面的独立
  球体/FCL 探针验证真实碰撞高度。平面局部偏移为零，基坐标 Z=-0.72 m 通过
  显式位姿表示，避免重复叠加安装变换。
- 每个 world 用例保留 `world.sdf` 及 SHA-256、`model_inputs.json`。
  后者记录碰撞相关 URDF/关节、10 个已安装碰撞网格及有效 SRDF、运动学、限位、
  规划配置的哈希，路径为软件包资源。它是启动输入指纹，不是原生节点独立重算
  机器人模型或可执行二进制的签名。

导入范围仅限轴对齐、父坐标相对位姿的盒体/平面初始快照。旋转或相对帧位姿、
嵌套模型/include、actor、有关节或非目标动态模型、环境网格均按失败关闭。
这不是通用 SDFormat 加载器、实时 Gazebo 状态镜像或 OctoMap/传感器等价证明。
可动物体先以初始 SDF 位姿表示，再作为规划中的附着载荷。

## 操作门槛

World 任务搜索 5 类工具俯仰姿态（0、+/-20、+/-35 度）和 8 个 yaw，TCP 偏移
0.115 m；每个生成器最多考虑 12 个抓取 IK、16 个放置 IK，原生任务上限 40 秒。
旧 profile 保留先前策略。没有通过移动障碍或关闭碰撞门槛获得通过结果。

通过的操作规划包含 10 次运动，其中 4 个 Cartesian、3 个夹爪、4 个附着载荷阶段。
审计关节限位、自碰撞和环境碰撞（关节步长 <=0.01 rad、手指 <=1 mm）、阶段连续性、
Cartesian 方向/朝向、具名手指目标、attach/detach 连续性、范围受限并恢复的接触许可，
以及规划抬升 >=79 mm、放置误差 <=5 mm、载荷最终倾角 <=0.001 rad、
回原位误差 <=0.001 rad。离散采样不等于连续碰撞认证。

旧默认目标 `(0.45, -0.16, 0.041)` 与辅助障碍相交，故意保留为失败用例，
报告接触对为 `static_auxiliary_obstacle - target_cube`。基线 RGB-D 目标显式指定为
`(0.45, -0.08, 0.041)`，挑战场景目标为 `(0.50, -0.30, 0.041)`。
没有自动搬移目标或接受不完整规划。

## 复现

构建两个软件包并 source 工作区后，每次使用新的输出目录。
对 `center_tall_barrier`、`positive_y_barrier`、`negative_y_barrier` 各重复 3 次：

```bash
python3 scripts/run_mtc_plan_smoke.py \
  --task-profile manipulation --scene-profile gazebo_world \
  --challenge-scenario center_tall_barrier --timeout-s 90 \
  --output-dir artifacts/runs/mtc_world_center_01
```

添加 `--rviz --hold-after-result-s 30` 可查看 MTC introspection；这仍是规划可视化，
不是接触仿真。基线正/负例使用同一 world，有/无显式 RGB-D 目标：

```bash
python3 scripts/run_mtc_plan_smoke.py \
  --task-profile manipulation --scene-profile gazebo_world \
  --place-position 0.45 -0.08 0.041 --timeout-s 90 \
  --output-dir artifacts/runs/mtc_world_rgbd_goal
python3 scripts/run_mtc_plan_smoke.py \
  --task-profile manipulation --scene-profile gazebo_world --timeout-s 90 \
  --output-dir artifacts/runs/mtc_world_invalid_goal
```

第二条应退出 1，记录放置 IK 碰撞原因。旧回归分别使用
`--task-profile manipulation --scene-profile baseline`、
`--task-profile single_goal --scene-profile none`、
`--task-profile multistage --scene-profile barrier`，各配新的输出目录。

下一步受控框架比较需先把 Python 场景管理器（目前仍用已验证的简化默认场景）
与本 SDF 快照对齐，再匹配起始状态、目标和抓取策略预算。
原生 MTC 的传感器输入、控制器执行与独立物理验证仍未完成。
