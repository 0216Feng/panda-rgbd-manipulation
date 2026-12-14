[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# M2 规划家族 90 组 Benchmark

本证据包含 30 个固定种子的障碍场景，以及 3 类 MoveIt 规划管线，共
90 组纯规划实验。每组实验均启动独立 Gazebo/MoveIt PlanningScene，并在
控制机械臂和夹爪前停止。因此结果衡量的是严格抓取候选预验证能力，不是
物理抓取可靠性。

## 实验结果

| 规划管线 / 规划器 | 严格通过 | 需要恢复 | 硬失败 | 平均规划时间 | 平均路径长度 | 平均障碍间隙 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| OMPL / RRTConnect | 16/30 (53.3%) | 12/30 | 2/30 | 39.3 ms | 2.773 rad | 13.0 mm |
| Pilz / PTP | 10/30 (33.3%) | 20/30 | 0/30 | 0.4 ms | 2.117 rad | 14.1 mm |
| STOMP / STOMP | 11/30 (36.7%) | 14/30 | 5/30 | 27.8 ms | 1.864 rad | 12.2 mm（10 个有效样本） |
| **总计** | **37/90 (41.1%)** | **46/90** | **7/90** | - | - | - |

![规划家族对比](planning_summary.svg)

严格成功率的 Wilson 置信区间为 31.5%-51.4%。失败实验保留在分母中。“需要
恢复”表示存在完成全局规划和碰撞评分的候选，但直接笛卡尔接触路径未通过 0.98
严格比例门槛；它不计为成功，也不代表物理执行。运行过程没有进程崩溃或单轮超时。

## 场景结论

受控矩阵暴露出了明显的方向不对称：

| 场景族 | 严格通过 | 需要恢复 | 硬失败 |
| --- | ---: | ---: | ---: |
| 中央高障碍 | 7/30 | 17/30 | 6/30 |
| 负 Y 侧障碍 | 30/30 | 0/30 | 0/30 |
| 正 Y 侧障碍 | 0/30 | 29/30 | 1/30 |

这是一项有价值的负面结果，而不是发布宣传指标：严格直接接近门槛对工作空间
一侧存在偏置。绝大多数正 Y 场景仍生成了可进入恢复流程的候选，这也解释了执行
流水线可能成功、但严格纯规划门槛失败的现象。M2 后续应预验证恢复轨迹，并在宣称
广泛障碍场景鲁棒性前重新运行这套冻结矩阵。

一次 STOMP 成功结果返回了碰撞库的“无上界间隙”哨兵值。报告将其排除，而不是
误当成物理距离；STOMP 间隙均值使用其余 10 个有效样本。

## 溯源信息

- 运行时源码 commit：`c7cf0f23c24e88018faec3a1ce613715da36bbbb`
- 运行时源码指纹：`26768de62f14b0af334d9a8696a17e34df513e3b6928f1da1e8cb4439e61b5f2`
- 报告生成 commit：`4c28764417119be1c1e19b98b2d6de66cb3f1bf7`、`fef1552680708a8337e648b609ace482187fdc02`
- 不可变 `results.jsonl` SHA-256：`94e24ddf81b6a8609544f17342f4973fda3714838204a411ca783ebeb8559819`
- 随机种子：`42`；工作空间扰动范围：`+/-0.02 m`
- 物理执行验证：**否**

报告生成改动仅过滤无上界间隙哨兵，并增加场景族以及严格/恢复/硬失败统计，没有
修改 `results.jsonl`、实验结果或运行时源码清单。

## 文件说明

- `results.jsonl`：90 组候选级不可变原始结果；
- `planning_trials.csv`：精简实验表；
- `summary.json`：按规划器和场景族聚合的指标；
- `planning_summary.md` 与 `.svg`：可读报告和图表；
- `grasp_ablation.*`：确定性的候选评分消融回放；
- `experiment_config.json`：完整实验参数；
- `source_manifest.json`：运行时源码 SHA-256 清单；
- `report_provenance.json`：报告派生和完整性记录。

原始 ROS/Gazebo 日志和生成的 world 仅保留在本地 `artifacts/runs/`。

## 复现命令

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

python3 scripts/run_grasp_candidate_benchmark.py \
  --trials 30 \
  --planning-family-suite \
  --challenge-obstacles \
  --challenge-jitter-m 0.02 \
  --seed 42 \
  --timeout-s 120 \
  --output-dir artifacts/runs/m2_planning_family_90
```
