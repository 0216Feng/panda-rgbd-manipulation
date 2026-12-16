[English](README.md) · [简体中文](README.zh-CN.md)

# v1.3 运动规划验收

**通过全部 8 项预登记判定。** 每阶段给定 3 秒，分阶段规划器在 40 组新输入上全部找到精确解。相对原生 RRT*，求解率提高 50 个百分点。相对标准 RRTConnect，24 对障碍轨迹的积分代价降幅中位数为 40.81%。两项结果分别回答能否求解、解的质量如何。

![求解率及每个匹配任务的路径代价降幅](results.zh-CN.svg)

[下载离线交互演示](explore.html?raw=1) · [逐项数据](primary.csv) · [统计与判定](summary.json) · [登记与模型摘要](registration.json) · [各阶段记录](primary.json)

## 在哪里节省了代价

第 2 组大跨度障碍任务中，两种 RRTConnect 方法均有精确解，最小采样净空分别为 12.085 和 12.160 mm。分阶段策略先找可行路径，再用剩余时间对绕障路径尝试平滑曲线和局部直连。它只接受通过运动检查且积分代价降低的路径。

| 轨迹阶段 | 标准 RRTConnect | 分阶段策略 |
| --- | ---: | ---: |
| 预抓取 | 1.366 | 1.365 |
| 转运 | 6.899 | 3.731 |
| 回零 | 6.374 | 2.349 |
| 总计 | 14.639 | 7.446 |

各段独立四舍五入。代价对关节空间弧长积分，密度包含平移雅可比矩阵最小奇异值与关节限位余量。最终检查在时间参数化后进行，每关节采样步长不超过 0.01 rad。代价降幅不等同于运动耗时降幅。

## 验收门槛

| 指标 | 结果 | 95% 区间 | 要求 |
| --- | ---: | ---: | ---: |
| 求解率差，分阶段减原生 RRT* | +50.00 个百分点 | +22.14 至 +66.70 | 下界 ≥−5 个百分点 |
| 障碍代价降幅中位数，24 对 | +40.81% | +23.94% 至 +45.02% | 至少 20 对，下界 ≥5% |
| 无障碍代价降幅中位数，16 对 | +0.402% | +0.317% 至 +0.501% | 下界 ≥−1% |
| 分阶段最小采样净空 | 7.095 mm | 逐项判定 | ≥5 mm |

降幅按每个输入的标准 RRTConnect 代价减分阶段代价，再除以标准代价。求解率差采用两个不一致事件的 97.5% Wilson 区间作差，给出近似保守区间。按场景分别对完整配对重采样 10,000 次，种子 13013。首轮已通过，未启用补样。结果仅覆盖 5 类模板，每类 8 个新布局，不能外推到全部场景。

- 24 对障碍任务中有 22 对代价下降。第 7、38 组分别增加 4.76% 和 1.00%。标准 RRTConnect 有 15 条障碍路径净空低于 5 mm，均保留。只看双方均达到 5 mm 的 9 对，降幅中位数为 45.30%。这项补充分析不改变判定。
- [同次搜索的内部改进](refinement.json)按后处理前的首解与优化结果计算。障碍降幅中位数为 50.29%，无障碍为 12.46%。这是优化步骤自身的贡献，和对外比较分开报告。

## 四种方法

| 方法 | 完整精确解 | 障碍精确解 | 超时任务 | 各阶段首解中位数 | 搜索超过 3 秒 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 原生 RRT* | 20/40 | 4/24 | 20 | 116 ms | 99/103 |
| 加速软代价 RRT* | 17/40 | 1/24 | 23 | 263 ms | 91/98 |
| 标准 RRTConnect | 40/40 | 24/24 | 0 | 28 ms | 0/120 |
| 分阶段策略 | 40/40 | 24/24 | 0 | 46 ms | 0/120 |

每种方法每个输入运行一次，轮换顺序。标准 RRTConnect 保留 MoveIt 默认扩展和路径简化。原生与加速 RRT* 分别出现 20、23 个近似解，均未计入精确解。所有方法设置相同预算，按实际事件计时。搜索略超预算与接口报告超时分别统计。标准 RRTConnect 从开始搜索量到首次连接后结束搜索，并要求后处理成功。分阶段方法从进入求解器量到精确首解，另记总耗时。各方法计时边界略有差异，首解时间只统计精确求解的阶段。

分阶段方法在 120 个阶段中最长求解调用为 2.907 秒，向上取整。其首解中位数的 95% 区间为 14–65 ms，按完整任务成组重采样。标准 RRTConnect 首解更早，分阶段方法用剩余预算改善路径。加速软代价 RRT* 的结果也说明，单次代价计算加速无法单独保证求解率提升。

## 复核与复现

冻结提交 `3e5db052`。先在[正序](forward.json)和[反序](reverse.json)下检查第 10、76 项及对照，分阶段 4/4 精确有解。[训练与历史补测](../v1.3-cost/native-connect-diagnostics.json)、[原统一判据](../v1.3-holdout/README.zh-CN.md)及[上一轮配对不足](../v1.3-split/README.zh-CN.md)均单列。新登记摘要为 `773d1a45f23f70890077a0d11571a274ed07b5e9a85e8ff0203b2521c19142b7`。

[先前两轮测速](../v1.3.0-plan.zh-CN.md)在相同四个配对阶段上，单次均时从 1677.3 降至 460.3 ns，降低 72.56%，达到 50% 要求。[本轮数值复核](primary-kernel.json)共抽查 1,666,760 次，最大相对误差 5.97×10⁻¹³，低于 10⁻⁸。秩亏、非有限或不支持的输入回退参考算法。

第一段命令从当前仓库离线复算。第二段供研究复现，在 ROS Jazzy 环境中从该测试提交的独立干净工作区执行。它会新建运行目录，使用原输入重复实验，不增加验收样本。两个构建选项默认关闭。全部试验仅规划。

~~~bash
python3 -B scripts/verify_v130_planning.py
python3 -B scripts/render_v130_planning.py --check
~~~

~~~bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --parallel-workers 2 --cmake-args \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DPANDA_FAST_SOFT_COST=ON -DPANDA_FEASIBLE_FIRST=ON \
  -DPANDA_SERIALIZED_SENSOR_BOUNDED_RENDER_DEFERRAL=ON \
  -DPANDA_BUILD_MOVE_GROUP_LIFECYCLE_FIX=ON -DPANDA_NATIVE_CLOCK_RECOVERY_PROBE=OFF
source install/local_setup.bash
set -e
mkdir -p artifacts/runs
study=artifacts/runs/dual-local
lock=artifacts/runs/plan.lock
mkdir "$study"
for order in forward reverse; do
  python3 -B scripts/diagnostics/run_feasibility_screen.py --dual --execute "$order" \
    --directory "$study/$order" --lock "$lock"
done
python3 -B scripts/diagnostics/run_v13_holdout.py register --dual --directory "$study/primary" --lock "$lock"
for size in 4 12 24 24 24 24 24 24; do
  python3 -B scripts/diagnostics/run_v13_holdout.py next --batch-size "$size" \
    --directory "$study/primary" --lock "$lock"
done
python3 -B scripts/diagnostics/report_v13_dual.py "$study"
~~~
