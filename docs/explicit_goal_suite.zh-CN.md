[English](explicit_goal_suite.md) | [简体中文](explicit_goal_suite.zh-CN.md)

# 显式目标实验协议

`run_explicit_goal_suite.py` 使用独立来源/会话协议 `explicit_goal_scene_source_v1` /
`explicit_goal_scene_session_v1`。预声明物体目标为 `panda_link0` 下的
(0.50,-0.30,0.041)，直立；落稳世界目标由桌面支撑、物体尺寸和安装变换推导。
物理误差仍按三维重算，保留原 1e-8 算术一致性要求，不把释放高度当作落稳高度。

原场景顺序、障碍、来源 120 秒期限、reset-v4、控制器/退出检查、任务 240 秒外层期限
和数值要求不变。固定资格 1 来源/2 任务，完整批次 10 来源/20 任务，每端 >=9/10；
避障资格 3 来源/6 任务须全通过，完整批次 30 来源/60 任务，每类障碍每端 >=9/10。
不替换已登记失败，追加账本保留全部尝试。

在 Ubuntu/ROS 环境、源码提交且干净后运行：

```bash
python3 scripts/run_explicit_goal_suite.py --family obstacle --mode qualification \
  --output-dir artifacts/runs/explicit_goal_qualification
python3 scripts/run_explicit_goal_suite.py \
  --output-dir artifacts/runs/explicit_goal_qualification --resume --execute
```

第一条只冻结计划。新 RGB-D 来源绑定计划、运行、场景类型、用途、提交和目标，所有
来源通过后才冻结输入并派发任务。双端目标相同；独立判读从采集世界/安装模型重建
终点准入，比较配置与实际运行目标，重算完整物理误差。旧判读器拒绝新显式目标数据，
旧协议/默认不隐式采用新目标。

资格通过且独立重判一致后，才能声明独立完整批次：

```bash
python3 scripts/run_explicit_goal_suite.py --family obstacle --mode cohort \
  --qualification-dir artifacts/runs/explicit_goal_qualification \
  --output-dir artifacts/runs/explicit_goal_cohort --execute
```

暂停/状态/恢复沿用[共享会话规则](resumable_experiments.zh-CN.md)，但须使用本入口；
外层日志另命名，不重启或覆盖 HALTED 会话。不得借用其他类型/源码/运行时或旧目标
资格输入。资格最多为 DEVELOPMENT_PASS_GOAL；完整数值通过为 PASS_GOAL /
explicit_goal_suite_limits_met，不授予旧门槛或 v1.1 稳定通过。旧恢复、固定及
91980f8 失败归档均独立保留。

这里只是冻结 RGB-D/直立先验及真值辅助载荷标定/验证的仿真。终点准入不证明机械臂
间隙、IK、转移、释放或撤离，仍须既有 MoveIt 与物理检查。软件实现不代表修复后物理通过。

开启完整带载路径预检查时，已有明确接近拒绝的直立候选可跳过终点查询：该分支没有
反向接近恢复，不可能因终点通过而成为合格候选。保留接近拒绝原因，终点仍未知，候选
仍不可行。倾斜恢复、可行候选、独立终点诊断及在途种子搜索均保留检查。这里只优化
查询，不放宽碰撞/关节裕量要求，也不表示物理成功率已改善。
