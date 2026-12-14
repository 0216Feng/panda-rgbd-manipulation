[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](mtc_execution.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](mtc_execution.zh-CN.md)

# MTC 仿真执行

这是开发接口，不是正式版验收结果。`mtc_plan_smoke.launch.py` 默认仍仅规划。
执行必须显式启用，且同时使用仿真时间、实测 `/joint_states`、视觉物体中心与
导入的 Gazebo 碰撞几何。

## 执行路径

MTC 生成并密集检查完整十动作任务，控制器适配层再通过 MoveIt
`/execute_trajectory` 执行机械臂轨迹，通过
`/panda_hand_controller/follow_joint_trajectory` 执行夹爪轨迹。
这不是 `Task.execute()` 或 MTC 的 `execute_task_solution` capability。

MoveIt 模型保留手指 mimic，Gazebo 使用两个独立的物理力矩执行器。适配层将
手指命令展开为双指、等比例重定时到至少两秒，并增加 100 ms 起始采样缓冲。
夹爪空间路径不变，也不绕过有界力矩 PID。机械臂采样与插值规划器的速度/加速度
比例为 0.15，笛卡尔规划为 0.2。每个执行机械臂段单独使用 MoveIt TOTG 重定时，
比例为 0.15、配置空间路径容差为 1e-5、重采样周期为 0.02 s；重采样后必须再次
通过密集碰撞、限位、端点连续性与笛卡尔直线审计，才允许发给控制器。终点速度
非零时拒绝执行，不放宽控制器要求。当前参数尚不是 Python/MTC 受控对照协议。
仅允许将有限且不超过 1e-8 rad/s 的 TOTG 终点浮点残差归零，原值、固定边界和
实际命令导数均保留；超过边界仍拒绝执行。

场景更新传递碰撞权限与附着物所有权，但清空关节状态字段，防止规划值覆盖
实测反馈。附着碰撞物仅是 MoveIt 记账；该路径不移动 Gazebo 物体，也不建立
物理附着约束。

## 安全与证据

- 确认机械臂、夹爪和反馈控制器都是 `active`，不只检查动作服务器是否可见。
- 要求新鲜、静止的关节反馈，消息时间与接收时间年龄均不超过 0.5 s；机械臂
  与手指速度分别不超过 0.02 rad/s、0.002 m/s。
- 执行前复核新鲜视觉中心，移动超过 5 mm 则拒绝执行。
- 每段运动都核对实测起点和终点：机械臂误差不超过 0.03 rad，单指不超过
  0.004 m。
- 控制器等待有界；超时只取消当前任务拥有的目标，取消确认与终态确认分开记录。
- 保留按序关节命令、终点反馈、场景所有权事件。
- 独立要求 Gazebo 抬升至少 0.05 m、放置误差不超过 0.05 m、最终倾角不超过
  15 度、物体反馈新鲜，并实测确认回 home。证据缺失或非有限值时失败关闭。

检测器提供已知直立 50 x 50 x 80 mm 盒体的中心，其姿态字段是抓取约定，不是
实测物体姿态；MTC 显式使用已知直立先验。现有 RGB-D 偏置来自仿真标定。
Gazebo 物体真值只用于独立评估，不作为 MTC 在线目标中心输入。本接口不等于
任意物体 6D 视觉、真机验证或工业安全认证。

## 复现

在 Ubuntu 24.04 / ROS 2 Jazzy 环境的仓库目录运行：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select panda_manipulation_cpp panda_manipulation
source install/setup.bash
python3 scripts/run_mtc_gazebo_smoke.py --output-dir artifacts/runs/mtc_execution/my_smoke
```

输出目录必须尚不存在。每次尝试冻结场景、源码指纹、有效模型输入、依赖版本、
原生结果、物理轨迹、验证与清理信号；ROS 发现与 Gazebo transport 独立隔离。
清理只针对本次 launch 进程组，不证明整个系统已经实现优雅退出。

增加 `--require-clean-shutdown`，要求物理执行通过且本次 launch 启动的每个节点
正常结束。脚本先只通知 launch 父进程，由其向子进程转发中断；有界进程组信号
升级会被记录，不能算作优雅退出。`shutdown_health.json` 保留启动/正常结束节点
集合及错误标记，`result.json` 将物理执行与退出健康分开报告。这一局部健康检查
不能代替干净环境的发布验收。

物理开发尝试和失败必须保留，单次 smoke 通过不能代替
[v1.1.0 正式验收](releases/v1.1.0-acceptance.zh-CN.md)。

可选的 headless [原生服务生命周期路径](native_service_lifecycle.zh-CN.md)
增加源码绑定诊断与严格退出复测。它不代表 GUI、原 CLI 入口或小样本物理 smoke
通过正式验收，须显式使用 `--native-services --require-clean-shutdown`。
