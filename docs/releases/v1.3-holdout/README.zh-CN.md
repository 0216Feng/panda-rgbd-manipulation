[English](README.md) · [简体中文](README.zh-CN.md)

# v1.3 首批留出验证 · 规划阶段

**求解率达到目标，配对路径代价未达到目标。** 这是 Gazebo 抓放之前的关节空间规划试验。仅使用固定模型与场景，没有派发机械臂动作。实验开关继续默认关闭。

[逐项数据](trials.csv) · [统计与判定](summary.json) · [训练模板曲线诊断](curve-fit.json) · [版本计划](../v1.3.0-plan.zh-CN.md)

## 三种方法，40 组输入

每类任务 8 个新关节布局，三种方法共享同一输入和种子，依次轮换先后。每阶段规划预算 3 秒。原生和加速两列使用 RRT*，加速列加入自定义软代价。分阶段列改用 RRTConnect，加上首解净空检查和限时路径缩短。因此跨列差异包含搜索策略变化，不能全部归功于计算内核。

| 任务 | 原生 | 加速软代价 | 分阶段 |
| --- | ---: | ---: | ---: |
| 基本无障碍 | 8/8 | 7/8 | 8/8 |
| 大跨度无障碍 | 8/8 | 7/8 | 8/8 |
| 基本障碍 | 0/8 | 0/8 | 8/8 |
| 镜像障碍 | 0/8 | 0/8 | 8/8 |
| 大跨度障碍 | 4/8 | 2/8 | 8/8 |
| 合计 | 20/40 | 16/40 | 40/40 |
| 有解率 95% Wilson 区间 | 35.2%–64.8% | 26.3%–55.4% | 91.2%–100% |
| 超时任务 | 20 | 24 | 0 |
| 每任务累计规划接口秒数，均值 ± 样本标准差 | 7.93 ± 1.58 | 7.53 ± 1.61 | 2.78 ± 2.41 |

失败任务可能提前结束，时间按实际调用累计。分阶段策略共 120 个阶段，首解平均 209 ms、中位 52 ms，求解阶段最大耗时 2.909 秒。两种 RRT* 的原始回执没有等价首解时钟，表中不以总时间代替首解。24 个分阶段障碍任务最小采样净空为 7.008 mm。加速 RRT* 的两项有解障碍任务中有一项未通过 5 mm 净空门槛。

## 时间与轨迹质量的 95% 区间

[补充统计](intervals.json)使用[只读复算程序](../../../scripts/diagnostics/replay_holdout_intervals.py)核对原始表格和判定摘要。下列结果用于解释首批试验，未改变预登记门槛。

| 指标 | 样本 | 估计值 | 95% 区间 |
| --- | ---: | ---: | ---: |
| 原生超时率 | 20/40 | 50% | 35.2%–64.8% |
| 加速软代价超时率 | 24/40 | 60% | 44.6%–73.7% |
| 分阶段超时率 | 0/40 | 0% | 0%–8.8% |
| 分阶段首解时间中位数 | 120 个阶段 | 52 ms | 9–72 ms |
| 分阶段障碍任务最小采样净空的中位数 | 24 项 | 7.307 mm | 7.139–9.396 mm |
| 每任务累计规划接口耗时的配对差中位数 | 20 对 | −8.901 s | −8.938 至 −8.878 s |

分阶段策略的预抓取、转运、回零首解时间中位数分别为 39、343、69 ms。两个 RRT* 对照缺失的首解时间仍留空。接口耗时差按分阶段减原生计算，仅含共同有解任务。RRT* 通常持续搜索到预算结束，这一差值包含提前结束带来的节省，不能直接解释为计算内核加速。净空只有 4 对共同有解，无法给出有限的双侧中位数区间。

超时率用 Wilson 区间。总体首解时间按任务成组重采样 10,000 次，种子 13013。其他补充中位数使用双侧符号检验反演的保守区间，少于 6 项时留空。区间依赖输入独立性假设，5 类模板限制了外推范围。

## 逐项判定

- 同输入比较，分阶段独有成功 20 项，原生独有成功 0 项。差值 +50 个百分点。两个不一致事件分别用 97.5% Wilson 区间再取差，近似保守 95% 区间为 +22.1 至 +66.7 个百分点。
- 共 20 对有解，刚好达到最低配对数。以原生积分代价为分母，逐对计算相对降幅。降幅中位数为 **−0.0081%**，95% 配对重采样区间为 **−0.0153% 至 −0.0021%**，未达到 +5%。10,000 次重采样，种子 13013。
- 16 对无障碍任务的路径长度都非常接近三段关节直线长度之和。4 对大跨度障碍任务的降幅为 +7.27%、+2.27%、−8.37%、+16.99%。其余 20 个只有分阶段方法求解的输入，不能计算配对收益。
- 40 个输入只覆盖 5 类模板，区间依赖采样假设。不能推断真实硬件上的结果，也不能把 40/40 当作端到端抓放成绩。

## 诊断与处理

第 32 组出现路径代价退化。用原有 baseline 和 wide 训练模板做独立数值诊断，固定每段端点，叠加两个正弦基函数，用 L-BFGS-B 优化关节空间曲线。每段 500 个区间复算，较直线的积分降幅分别为 0.49% 和 0.69%。这只说明当前参数化下局部改善有限，未做碰撞或时间参数化验证，也没有给出全局下界。

本次点估计本身不达标，不触发仅为缩小区间而设的扩量。保留原 5% 指标，不删除无障碍样本，不替换失败。下一轮先在训练模板上研究统一评价代价与在线优化目标的差异，使用未参与本次调试的新输入独立确认。

固定原生 20 条成功轨迹时，16 个无障碍输入各自的代价降幅上限都小于 5%，整体中位数上限为 **3.86605%**。这是标称模型下的事后估计，原始批次仍未通过。详见[推导、逐项上限与模型复核](ceiling.zh-CN.md)。

## 回放

冻结提交 `ee658cb9`，登记摘要 `85e3f7e9f33b5fd27db8637c071e07737d5beccb1986880c18df170ca73c8645`。首次登记 `210bd89c` 因空前缀检查出错，实际执行 0 项。修复后核对布局、种子、预算、判据和规划器源码一致。原件按独立目录保留。每行 slot 对应 `trial_NNN/launch.log` 和 `slots/NNN.terminal.json`。

```bash
# From the original clean installation, with the ROS environment sourced
study=artifacts/runs/v13-holdout-ee658cb9
python3 -B scripts/diagnostics/run_v13_holdout.py review --directory "$study"
python3 -B scripts/diagnostics/report_v13_holdout.py "$study"
```

从受测提交的独立干净工作区运行。与原批次复核分开，新采集必须用新目录。每个输入只运行三种方法各一次，24 项为单次派发上限。异常时停止，保留现场。

```bash
set -e
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --parallel-workers 2 --cmake-args \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DPANDA_FAST_SOFT_COST=ON \
  -DPANDA_FEASIBLE_FIRST=ON -DPANDA_SERIALIZED_SENSOR_BOUNDED_RENDER_DEFERRAL=ON \
  -DPANDA_BUILD_MOVE_GROUP_LIFECYCLE_FIX=ON -DPANDA_NATIVE_CLOCK_RECOVERY_PROBE=OFF
source install/local_setup.bash
mkdir -p artifacts/runs
study=artifacts/runs/holdout-local
lock=artifacts/runs/plan.lock
python3 -B scripts/diagnostics/run_v13_holdout.py register --directory "$study" --lock "$lock"
for size in 3 12 21 24 24 18 18; do
  python3 -B scripts/diagnostics/run_v13_holdout.py next --directory "$study" --lock "$lock" --batch-size "$size"
done
python3 -B scripts/diagnostics/report_v13_holdout.py "$study"
```
