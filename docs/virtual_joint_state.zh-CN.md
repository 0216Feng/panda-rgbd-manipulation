[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](virtual_joint_state.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](virtual_joint_state.zh-CN.md)

# 虚拟关节状态约定

仅规划任务必须在阶段间传递完整受控机器人状态。机械臂轨迹终点不能清空手指；回
home 必须从上一段虚拟终点开始，不能使用尚未运动的 Gazebo 反馈。

## 已实现约定

- 显式 home 包含七轴与两个手指变量。稀疏轨迹终点按名称合并到上一状态，保留
  未被控制的关节；重复名称与非有限数值被拒绝。
- `validate_plan_only_gripper` 默认关闭、需显式启用。开爪在候选预验证**之前**
  完成，保证候选规划与后续机械臂运动使用相同手指状态。物理控制器行为不变。
- 双指同步采样保留机械臂位置，包含两端点，步长不超过 1 mm。全机器人
  `GetStateValidity` 使用空 group 与 robot-state diff，保留场景管理的附着物。
- 每个手指阶段**总墙钟截止时间**为 5 秒。碰撞、缺失数据或超时均按失败关闭，
  只有完整验证的扫掠才能提交终点；迟到回调不能推进已结束/失败的阶段。
- 虚拟回 home 从实际虚拟撤离终点出发，只约束七轴；实际执行仍使用实测状态。
- MTC 输出实际九变量初始状态，而不是只声明参数。runner 拒绝缺失或不一致回读。

## 复现

在 ROS2 Jazzy workspace 中构建并 source 两个项目包，使用新目录，勿覆盖冻结证据。

```bash
python3 scripts/run_grasp_candidate_benchmark.py --trials 3 \
  --challenge-obstacles --full-pipeline-plan-only --validate-virtual-gripper \
  --initial-finger-position 0.024 --gripper-open-position 0.035 \
  --scene-profile gazebo_world --timeout-s 180 \
  --output-dir artifacts/runs/virtual_joint_state_new

python3 scripts/run_mtc_plan_smoke.py --task-profile manipulation \
  --scene-profile gazebo_world --challenge-scenario center_tall_barrier \
  --place-position 0.50 0.30 0.041 \
  --output-dir artifacts/runs/mtc_virtual_center_new

python3 scripts/check_static_scene.py --scene-profile gazebo_world \
  --world artifacts/runs/mtc_virtual_center_new/world.sdf \
  --reference-model-inputs artifacts/runs/mtc_virtual_center_new/model_inputs.json \
  --check-virtual-fingers --output-dir artifacts/runs/finger_negative_new
```

将 MTC 命令的场景换为 `positive_y_barrier`、`negative_y_barrier`，并分别使用新目录。
以上规划/探针命令均不执行控制器。负对照只在单次请求中加入球体，要求实际出现手指/
球体接触，不修改全局场景。

## 证据与后续门槛

[源码绑定检查点](../artifacts/baselines/m2_virtual_joint_state_20260927/README.zh-CN.md)：
Python 精确场景完整链 2/3、MTC 规划 3/3、一次实际碰撞负对照，以及一次**独立默认
场景物理**回归。正 Y 超时仍算失败，不冒充恢复成功。
三轮 Python 日志均有间隙评分服务 `-11` 崩溃；原始流水线成功不是服务健康验收
（0/3），修复和失败关闭报告是稳定发布前的必要门槛。

本增量只对齐显式初始关节与开爪。Python 闭爪 0.022 m、释放 0.028 m，MTC 闭爪
0.024 m。比较框架之前还需对齐 TCP/候选、目标物生命周期/接触许可、规划设置/分辨率、
预算与验收。后续继续诊断正 Y 失败，开展受控重复/扰动矩阵，接入 MTC 传感器候选及
控制器/接触执行。M2 保持进行中。
