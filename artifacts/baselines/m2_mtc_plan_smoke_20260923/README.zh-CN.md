[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# M2 MoveIt Task Constructor 规划 Smoke

这份不可变产物验证 C++ 包中的首个原生 MoveIt Task Constructor（MTC）集成。
任务从确定性的 Panda home 关节状态出发，由 MTC `MoveTo` 阶段通过具名 OMPL
配置 `RRTConnectkConfigDefault` 规划到一个关节空间目标。

- 最终状态：`SUCCESS`
- 解数量：1
- 规划耗时：`0.303844 s`
- 起点状态：固定关节位置
- 规划框架：MoveIt Task Constructor
- 管线/规划器：`ompl` / `RRTConnectkConfigDefault`
- 物理执行验证：否
- 控制器指令：未发送
- 源码指纹：`48e29bd6d54eef6ca3c05172a0687be066993aaaa277d92a849df5f379ea235f`

这是一项独立集成 smoke，不是 MTC 抓取放置对照实验，也不构成可靠性结论。它证明
当前 MTC runtime 能加载 Panda 模型、解析指定规划器、构建任务并得到解，且不依赖
`/joint_states`、Gazebo 或控制器。

构建并 source workspace 后，在仓库根目录复现无界面运行：

```bash
python3 scripts/run_mtc_plan_smoke.py \
  --output-dir artifacts/runs/mtc_plan_smoke
```

通过 RViz 检查规划解：

```bash
python3 scripts/run_mtc_plan_smoke.py --rviz --hold-after-result-s 30
```

`result.json` 是机器可读判定；`experiment_config.json` 记录三个相关 runtime 包版本，
并通过 `source_manifest.json` 绑定源码；`run.log` 保留规划器选择轨迹，同时移除机器
特定路径。
