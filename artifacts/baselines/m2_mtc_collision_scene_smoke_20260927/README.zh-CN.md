[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# MTC 碰撞场景规划烟测

本次源码绑定增量为原生 C++ MoveIt Task Constructor 路径增加两个碰撞物和独立
轨迹审计。保留的五次运行全部通过，其中三次使用同一个冻结障碍场景。这是集成
烟测，不是物理抓取 benchmark，也不用于估计总体可靠性。

## 结果

| 运行 | 运动阶段 | 耗时 (s) | 轨迹点 | 审计状态数 | 最小世界间隙 (mm) | 关节 L1 路径 (rad) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| [单目标](single_goal/result.json) | 1 | 0.342 | 8 | 39 | 不适用 | 1.085 |
| [无场景](no_scene/result.json) | 3 | 0.337 | 30 | 243 | 不适用 | 5.039 |
| [障碍 1](barrier_01/result.json) | 3 | 0.416 | 41 | 311 | 2.290 | 7.104 |
| [障碍 2](barrier_02/result.json) | 3 | 0.501 | 40 | 331 | 12.623 | 10.494 |
| [障碍 3](barrier_03/result.json) | 3 | 0.436 | 46 | 396 | 12.628 | 12.036 |

`elapsed_s` 包含模型、任务、场景构建与规划，不包含 launch 启动和最后的独立审计。
它不是纯 OMPL 求解耗时，也不是完整任务耗时。随机规划导致路径不同，不能凭这组
小样本推断效率优势。

## 场景与审计

- 支撑面为 `1.2 x 1.2 x 0.04 m` 盒体，在机器人模型坐标系中位于
  `(0.4, 0, -0.04)`。
- `0.04 m` 立方体通过 link-7 碰撞网格采样的确定性搜索，放在
  `(0.414064, -0.0185851, 0.667302)`。所需端点无碰撞，端点机器人到障碍物的
  最小间隙为 35.288 mm。
- transfer 关节目标为 `[-0.75, -0.55, 0.25, -2.05, -0.10, 1.75, 0.50]`。
  相比早期多阶段烟测，关节 1 从 `-0.35` 调整为 `-0.75`，以获得更长的搬运段；
  不应直接与旧任务比较路径长度或耗时。
- 每条直接关节插值最多审计 101 个状态，碰撞标记为 `[false, true, false]`：
  障碍确实阻断直接 transfer，而不是让端点本身碰撞。
- OMPL 使用 `longest_valid_segment_fraction=0.001`；每个 MoveTo 阶段及任务
  的规划边界为 10 秒。runner 另有独立的墙钟超时。
- 独立检查串行解的阶段顺序、目标端点及 0.001 rad 内的连续性、关节限位、
  全机器人自碰撞和世界碰撞。每段按最大单关节步长 0.01 rad 重采样；
  三次障碍解均具有正的采样世界间隙。

密集离散检测不等于连续扫掠体积安全证明。最小观测间隙 2.290 mm 不能作为硬件
部署的安全裕度。该合成场景尚未与 Gazebo 抓放 world 对齐，本结果也不验证
Cartesian 抓取阶段、夹爪运动、载荷附着、控制器执行或物理结果。

## 复现与溯源

构建两个 ROS 包并加载 workspace 后：

```bash
python3 scripts/run_mtc_plan_smoke.py \
  --task-profile multistage --scene-profile barrier --timeout-s 60 \
  --output-dir artifacts/runs/mtc_collision_scene
```

增加 `--rviz --hold-after-result-s 30` 可查看 MTC introspection。每次使用新输出
目录。每个保留目录均包含清理本机路径后的原始日志、结果、配置和源码清单。
共同运行时源码 SHA256：
`1d64b7cfe054d43c720232541abf0c844ea501d01d1b4b1d73479ec2202f8f1a`。
版本：MoveIt core `2.12.4`、Panda 配置 `3.1.0`、MTC core `0.1.8`。
全部结果明确设置 `execution_performed=false` 和
`physical_execution_verified=false`。
