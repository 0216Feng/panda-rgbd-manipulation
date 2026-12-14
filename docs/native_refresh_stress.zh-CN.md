[English](native_refresh_stress.md) | [简体中文](native_refresh_stress.zh-CN.md)

# 模拟器受控刷新压力诊断

这是新的诱发干预协议，不延长 74404ef 已结束的三次自然诊断。使用三份新正 Y RGB-D
来源和三项 Native 任务，世界 Y 轴固定扭矩为 0.005/0.010/0.015 N·m，各持续 50 ms，
仿真时钟延迟 10 ms，力为零。目标和清除通道限模拟器 target_cube wrench bridge。
目标、场景、2 mm/1 度、机器人锚点及原 40 秒账本不变。

仅新鲜首次 native_calibration_suffix 检查点可触发：物体处于持有阶段、刷新已开启、
模型未应用。只作用一次，忽略事务 2；持续时间、墙钟超时、时钟回退或关闭时请求清除。
墙钟检查是软件期限，不是硬实时保证。延迟、未完整清除或中止的暴露不算合格刺激。

Native 同时在进度话题和终态保存精确检查点，独立判读绑定检查点，重算固定扭矩/力/
目标/时间/干预来源/清除生命周期，再验证全部原测量、模型、刷新、预算、命令、物理、
回零及退出要求。APPLIED 只证明已发布命令，不证明物体实际转动或恢复成功。位姿与
时钟不改写，旧判读器和自然诊断拒绝新用途/作用范围。

```bash
python3 scripts/run_native_refresh_stress_diagnostic.py \
  --output-dir artifacts/runs/native_refresh_stress
python3 scripts/run_native_refresh_stress_diagnostic.py \
  --output-dir artifacts/runs/native_refresh_stress --resume --execute
```

须源码提交且干净、运行时匹配；第一条仅冻结计划。暂停/状态/恢复使用本入口和自然
诊断同名参数。来源全部先冻结，失败不替换，不追加到通过。count=0 或 count=1 但
任务失败均不证明刷新恢复；完整矩阵未验证分支时，即使普通任务成功也退出 1。
诱发恢复不等于自然可靠性、资格、真机安全或稳定验收。旧失败和自然未触发结果保留
原义，不重命名成修复成功。

可用[只读响应诊断](calibration_response_diagnostic.zh-CN.md)查看保留记录中的父坐标系
旋转轴、各阶段样本和观测空窗。该工具不改变本协议、不重跑实验，也不授予恢复结论。
