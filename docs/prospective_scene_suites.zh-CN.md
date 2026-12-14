[English](prospective_scene_suites.md) | [简体中文](prospective_scene_suites.zh-CN.md)

# 固定与避障场景可恢复验证

`scripts/run_prospective_scene_suite.py` 用于事先声明新的、绑定源码的仿真批次，
不追加或改写已经完成的随机恢复批次。每次尝试启动新世界，只在任务边界恢复，
不恢复 Gazebo 内存或半条运动轨迹。来源协议为 `prospective_fixed_obstacle_source_v1`，
追加式编排协议为 `prospective_fixed_obstacle_session_v1`。不加 `--execute` 不启动 ROS。

## 预声明矩阵

| 类型 | 独立资格验证 | 后续完整批次 | 数值要求 |
| --- | --- | --- | --- |
| `fixed` | 1 份新 RGB-D 来源、2 项双端任务 | 10 份新来源、20 项任务 | 每端至少成功 9/10 |
| `obstacle` | 3 份新来源、6 项双端任务，每类障碍一个场景 | 30 份新来源、60 项任务 | 每类障碍每端至少 9/10，因此每端至少 27/30 |

Native/Python 按原登记场景顺序交替执行。每份来源均无操作动作，并绑定准确的计划、
运行、场景类型、用途、源码提交与世界。全部来源通过后才能冻结输入集合并派发任务；
资格图片不能用于后续完整批次。原数值阈值、碰撞检查、控制器失败拒绝、退出要求、
SDK/传感器指纹均不改变。强制使用完整位姿稳定重置 v4 执行档位；新编译库指纹不同
不能静默替代登记库。每份不可变来源计划内嵌完整协议清单。

## 执行

在 Ubuntu/WSL 中加载 ROS 和现有安装环境，先提交源码。源码未提交或源码/运行时
身份变化会拒绝执行。以下目录应为新目录；重新声明另一批次时使用新名称。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/run_prospective_scene_suite.py \
  --family fixed --mode qualification --execute \
  --output-dir artifacts/runs/prospective_fixed_qualification
```

资格完成且全部成功后，完整批次会独立重判其来源与任务证据，绑定其计划和事件头，
再采集一套新的输入：

```bash
python3 scripts/run_prospective_scene_suite.py \
  --family fixed --mode cohort --execute \
  --qualification-dir artifacts/runs/prospective_fixed_qualification \
  --output-dir artifacts/runs/prospective_fixed_cohort
```

避障验证使用 `--family obstacle`，并使用独立资格/完整批次目录。其他场景类型、
源码提交、档位或运行时的资格不能借用。不加 `--execute` 仅冻结计划；完整批次即使
仅生成计划，也必须先重判资格。计划生成不等于物理任务已完成。

## 暂停与续跑

在第二个终端请求边界暂停：当前尝试正常完成、判分、清理后停止派发。状态查询不启动任务。

```bash
python3 scripts/run_prospective_scene_suite.py \
  --output-dir artifacts/runs/prospective_fixed_cohort --pause --reason "user break"
python3 scripts/run_prospective_scene_suite.py \
  --output-dir artifacts/runs/prospective_fixed_cohort --status
python3 scripts/run_prospective_scene_suite.py \
  --output-dir artifacts/runs/prospective_fixed_cohort --resume --execute
```

`--pause-now` 是受监督取消，不是真机硬实时急停。已有成功/失败均不重跑；一次明确
确认的中断可以创建第二个尝试目录，不覆盖第一次，所有尝试都保留。恢复会检查哈希、
冻结输入、事件链、源码/运行时和独占调度。调度器异常退出需要明确确认；退出清理无法
证明、来源/完整性或控制器故障会中止，不能通过补跑替换。详见[共享暂停规则](resumable_experiments.zh-CN.md)。
退出码：查询/计划或完整通过为 0，PAUSED 为 75，失败为 1，拒绝准入为 2。
不能把暂停当作前置验证成功。

## 证据与边界

`status.json` 是可重建视图；`events/`、尝试清单、监督日志、`acquisition_plan.json`
和 `corpus.json` 保留证据。成功与失败均计入预先固定的分母。资格最多得到
`DEVELOPMENT_PASS_SCENE`；完整批次满足原数值要求才能得到 `PASS_SCENE` 和
`prospective_suite_limits_met=true`。旧 v1/v2 门槛以及 `stable_acceptance_completed`
仍为 false；正式发布须单独审核全部 [v1.1 验收项](releases/v1.1.0-acceptance.zh-CN.md)。

这里验证的是仿真物理任务，使用冻结的 RGB-D 位姿及已知直立方块先验；载荷标定和
验证使用 Gazebo 真值。不能据此声称真实机械臂、持续实时视觉、任意物体、人工中断后
无偏可靠性或不同任务框架的因果排名。避障任务成功本身不等于连续碰撞证明，还需保留
既有分阶段世界间隙、接触、物理放置及回零证据。
