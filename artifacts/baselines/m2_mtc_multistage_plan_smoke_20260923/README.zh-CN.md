[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# M2 MTC 多阶段规划 Smoke

这份不可变产物将原生 C++ MoveIt Task Constructor smoke 从单个运动阶段扩展为
包含三个连续状态传递阶段的串行任务：

1. `move to pre-grasp`
2. `transfer above place`
3. `return home`

完整任务通过 OMPL 具名配置 `RRTConnectkConfigDefault` 在 `0.299680 s` 内得到
1 个解。

- 最终状态：`SUCCESS`
- 运动阶段：3/3
- 解数量：1
- 起点：固定 Panda home 关节位置
- 控制器执行：否
- 物理执行验证：否
- 源码指纹：`adfabb7d642e99cfd300b0d1f0c175a1a2b3301d8b9c87fc787105e55f814f33`

该结果证明 MTC 串行状态传递与回 home 规划可用，但仍是关节空间规划 smoke。
任务尚未包含 PlanningScene 碰撞物、Cartesian 接近/抬升阶段、夹爪语义、接触或
物理执行。

构建并 source workspace 后复现：

```bash
python3 scripts/run_mtc_plan_smoke.py \
  --task-profile multistage \
  --output-dir artifacts/runs/mtc_multistage
```

增加 `--rviz --hold-after-result-s 30` 可查看 MTC 解。本目录同时保留机器可读判定、
运行时版本、源码清单和脱敏日志。
