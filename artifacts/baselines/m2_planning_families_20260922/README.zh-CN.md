[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# M2 MoveIt 规划家族集成证据

这份精简的仅规划证据由提交 `2a34511` 生成。两组矩阵共用源码指纹
`049673c7db66157adaf7ce0abafce50041bd8739c3c835fab5ff2b0916ac8452`。每一轮都使用全新的 Gazebo/MoveIt PlanningScene，并在发送机械臂或夹爪指令前终止。

## 结果

| 矩阵 | OMPL / RRTConnect | Pilz / PTP | STOMP / STOMP |
| --- | ---: | ---: | ---: |
| 无障碍基线 | 1/1 | 1/1 | 1/1 |
| `center_tall_barrier` | 1/1 | 0/1 | 0/1 |

无遮挡基线确认三条具名 MoveIt 管线均被实际加载，并在相同任务约束下生成严格可行抓取候选。该结果只用于集成检查，不是可靠性估计。

中央高障碍体现了方法差异：

- OMPL/RRTConnect 找到严格可行的绕行路径，所选候选最小障碍间隙为 `3.7 mm`。
- Pilz/PTP 生成直接点到点路径，有符号障碍穿透范围为 `-65.3 mm` 至 `-93.2 mm`，四个抓取 yaw 全部被拒绝。
- STOMP 正确加载，但四个抓取 yaw 均未能在 1001 次迭代后找到有效解。

两个失败都保留在分母中，分别反映碰撞拒绝和优化器收敛行为，不是启动失败。合计 6 轮尚未达到 M2 的 90 轮样本门槛。

![无遮挡规划家族对比](baseline/planning_summary.svg)

![中央高障碍规划家族对比](center_barrier/planning_summary.svg)

## 证据结构

每个矩阵目录包含：

- `planning_trials.csv` 与 `summary.json`：精简单轮和汇总数据；
- `results.jsonl`：候选级结果，包括失败碰撞路径；
- `planning_summary.md` 与 `.svg`：自动生成的可读对比；
- `experiment_config.json`：完整 runner 参数；
- `source_manifest.json`：源码、launch、配置与测试文件的 SHA-256 指纹；
- `grasp_ablation.*`：对存在严格候选集的样本进行确定性评分回放。

原始 ROS/Gazebo 日志和生成 world 仍保存在本地 `artifacts/runs/`。实验设计与结果解释见 [ADR 0003](../../../docs/adr/0003-multi-pipeline-planning-benchmark.zh-CN.md)。

## 复现

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

python3 scripts/run_grasp_candidate_benchmark.py \
  --trials 1 --planning-family-suite --timeout-s 120 \
  --output-dir artifacts/runs/m2_planning_family_baseline

python3 scripts/run_grasp_candidate_benchmark.py \
  --trials 1 --planning-family-suite \
  --challenge-obstacles --challenge-scenario center_tall_barrier \
  --timeout-s 120 \
  --output-dir artifacts/runs/m2_planning_family_center_barrier
```
