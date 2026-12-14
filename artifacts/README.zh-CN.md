[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# 实验产物

## [v1.1.0](baselines/v1.1.0/README.zh-CN.md)

2026 年 12 月 15 日发布。七项仿真门槛已关闭。固定、随机、避障共 140 次抓放通过，另有 20 项运动中停止通过。规划消融 65/90 有解，未证明自定义目标带来性能收益。

历史候选记录只用于追踪开发过程，不表示每个候选都在 GitHub 有同名标签。原始捕获、主机信息、私有日志和未公开的归档不随版本发布。

提前失败采集归档保留源失败和
原生诊断未运行。Python 3678 项通过，新 errno 61 栈定位到 Windows 挂载的活动
启动日志读取，不证明存储修复或实际提前采集延迟改善。

JSON 精确解码修复通过 Python 3639
项、C++ 336 项、三十输入离线精确检查和 180 个相邻值拒绝。失败设置的新物理
任务通过，旧失败/未运行不变，扩大门槛仍 OPEN。

未完成随机批次保留三十有效源、
七任务成功、一原生运动前失败及五十二个 UNRUN。捕获输入离线复现证明默认
JSON 解析一 ULP 偏差，诊断不计物理尝试，旧结果不升级。

采集异常来源归档将六次
无动作观察与三份新资格源、六次物理任务成功分开。原失败保留，不授予 errno 61
根因/修复或正式随机/稳定门槛。Python 3579 项通过。

变化世界适配器归档保留负 Y
两次任务成功、中心 Y 源失败及五个 UNRUN。三次单独无动作诊断未复现，不能
替换资格，扩大随机/稳定门槛仍 OPEN。

传感器输入固定批次 v2
在源码 475bda5 记录原生 10/10、Python 10/10，两个资格另计，无替换，二十二份
采集均独立回读。CSV、物理结果图、源码/运行身份及历史失败可追溯。只通过当前
源码固定门槛，扩大场景与稳定门槛仍 OPEN。

[障碍扩展距离负结果](baselines/m2_conditioning_barrier_range_v1_20261003/README.zh-CN.md)
保留 18 次尝试和 499 项源码绑定。自定义目标在两个距离下均为 0/3，六次原版
搜索统计缺失。原生任务结果与无效数据集判定分别保留，不关闭发版门槛。

[Release 单拷贝诊断](baselines/m2_conditioning_single_copy_v1_20261003/README.zh-CN.md)
保留十二轮配对尝试、342 项源码绑定、30 份类型化报告和图表。指标耗时中位降低
6.9059%，但两模式各通过 3/6 任务规划且全部障碍失败。这是计时证据，不是物理
或正式版验收。

生成的 benchmark 数据统一放在项目源码之外，便于快速浏览源码与运行入口。

## 目录结构

- `baselines/`：主 README 引用的精选 benchmark 报告。
- `current/`：支持当前开发工作的近期诊断运行。
- `runs/`：新本地实验的默认输出目录，Git 会忽略该目录。
- `archive/`：按主题整理的历史实验，Git 会忽略该目录。
- `archive_manifest_20260829.csv`：2026-08-29 整理时每个文件的原始名称、新路径、类型、大小和修改时间。

2026-08-29 整理过程中没有删除历史实验。

最终公开发布证据见 [`baselines/v1.0.0/README.zh-CN.md`](baselines/v1.0.0/README.zh-CN.md)。该目录保留精简报告与源码/配置指纹，原始日志和生成 world 不进入 Git。

仅规划的 M2 证据独立记录在
[`baselines/m2_grasp_candidate_planning_20260922/README.zh-CN.md`](baselines/m2_grasp_candidate_planning_20260922/README.zh-CN.md)，
避免将规划器质量指标误解为物理可靠性。
首份显式 OMPL/Pilz/STOMP 集成对比保存在
[`baselines/m2_planning_families_20260922/README.zh-CN.md`](baselines/m2_planning_families_20260922/README.zh-CN.md)。

原生 MTC 静态 world 几何与完整任务规划记录在
[`baselines/m2_mtc_gazebo_geometry_20260927/README.zh-CN.md`](baselines/m2_mtc_gazebo_geometry_20260927/README.zh-CN.md)。
这批有意保留精简脱敏日志、冻结 SDF 与模型资源指纹，包括预期的不安全目标失败。
这一例外不公开本机路径，也不改变 v1.0 证据。

[Python/MTC 共享几何检查点](baselines/m2_shared_collision_scene_20260927/README.zh-CN.md)
保留实际场景/模型回读、当前源码 MTC 规划、独立的默认 Python 物理回归和较早超时。
有界范围内的脱敏日志保留，用于审计失败诊断。

新增[虚拟关节状态检查点](baselines/m2_virtual_joint_state_20260927/README.zh-CN.md)
分别保留 Python 完整规划 2/3（含正 Y 超时）、原生 MTC 回归 3/3、实际手指碰撞
负对照和一次独立默认物理回归，不作框架速度或可靠性对比。

[平面间隙修复](baselines/m2_plane_clearance_20260927/README.zh-CN.md) 保留原生崩溃
调用栈、实际双侧距离反例、源码分开的缓存失败、修复后的 2/3 完整规划及独立启用
评分的 RGB-D 物理回归。正 Y 仍失败，不宣称可靠性提高或 MTC 物理执行。

[实测抓取间隙检查点](baselines/m2_clearance_gate_20261001/README.zh-CN.md) 保留显式
TCP 诊断、5 mm 候选门槛、分支重测历史、精确场景完整规划 3/3、预期拒绝和独立
RGB-D 物理 1/1。较早 TCP 失败、立即剪枝 2/3 均绑定各自源码；精选脱敏日志与
SDF 独立保留，不宣称完整任务间隙认证。

## 新实验

[精确状态缓存诊断](baselines/m2_conditioning_cache_ablation_v1_20261002/README.zh-CN.md)
保留全部十二轮尝试、十次规划失败、329 项 Git 绑定及配对计时图。优化目标未通过，
缓存仍默认关闭。这是开发证据，不是新发布版本或物理验收结果。

安装态 ROS 图退出回归
记录三次六节点干净退出，不覆盖 Gazebo 清理。
MTC 实测起点检查点
记录实际 Gazebo 反馈驱动的三次完整规划、反馈故障拒绝及较早探针失败；MTC
控制器执行仍待完成。

每次实验应使用独立目录，不要将报告直接写入项目根目录：

```bash
mkdir -p artifacts/runs/my_experiment
python3 scripts/run_gazebo_physics_benchmark.py \
  --trials 1 \
  --csv artifacts/runs/my_experiment/results.csv \
  --markdown artifacts/runs/my_experiment/report.md \
  --svg artifacts/runs/my_experiment/chart.svg \
  --log-dir artifacts/runs/my_experiment/logs
```

只有在样本量、配置、成功标准与失败统计均记录清楚后，才能把 `runs/` 中的结果提升到 `baselines/`。
