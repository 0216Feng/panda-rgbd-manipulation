[English](native_refresh_diagnostic.md) | [简体中文](native_refresh_diagnostic.zh-CN.md)

# Native 刷新物理诊断

`run_native_refresh_diagnostic.py` 预声明恰好 3 份新无动作 RGB-D 来源及 3 项 Native
任务：正 Y 障碍重复 1–3，原目标/障碍几何，放置点 (0.50,-0.30,0.041)，reset-v4
加显式刷新 v1。这是开发分支覆盖，不是资格或可靠性批次。来源/会话协议独立命名为
native_refresh_diagnostic_source_v1 / native_refresh_diagnostic_session_v1，诊断图片
不能借给旧资格。全部来源先通过、冻结，再派发任务。

加载 ROS/安装环境、源码提交且干净后：

```bash
python3 scripts/run_native_refresh_diagnostic.py \
  --output-dir artifacts/runs/native_refresh_diagnostic
python3 scripts/run_native_refresh_diagnostic.py \
  --output-dir artifacts/runs/native_refresh_diagnostic --resume --execute
```

第一条仅冻结计划。状态/暂停/恢复使用同目录的 --status、--pause、--pause-now、
--resume --execute，外层日志另命名。重验源码、二进制/运行时、输入、事件链及文件；
中断尝试有界且保留，已有失败不重跑。来源/完整性/控制器故障 HALT，不补新样本。

判读仅显式准入具名 Native 刷新诊断，目标/档位/世界/运行时均须匹配；原物理、接触、
几何、数值、回零、预算及严格退出门槛全部保留，接受与拒绝事务均重判。旧固定/目标
判读器仍拒绝该模式。

count=0 的普通成功不算刷新覆盖；须独立完整任务通过且恰好一次有效刷新。count=1
但任务失败也不算覆盖。终态次数缺失或坏格式保留为未知失败，不补零。报告保留原定
三个槽位，未验证就报告未验证，不追加到通过为止，不用外力、伪造位姿/时间戳制造覆盖。

完整诊断退出 0 须至少一项独立验证刷新且原定槽位全部记录，不等于全任务成功。
退出 1 为已完成但未验证或 HALTED，75 为暂停，2 为拒绝准入。计划/查询退出 0 可以
完全没有物理任务。任何结果均不授予资格或 v1.1 稳定验收，之后仍须新版本独立资格。

[独立模拟器受控压力协议](native_refresh_stress.zh-CN.md)是显式干预，不延长或重新解释
本自然矩阵。
