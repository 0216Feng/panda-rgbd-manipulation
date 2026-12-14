[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# M2 MTC 操作规划烟测

日期：2026-09-27。范围：原生 C++ **仅规划**，没有控制器执行或接触物理仿真。
三次独立进程运行均通过完整任务审计。这是固定场景的小样本集成烟测，不是抓取
可靠性 benchmark。

五次运行（含两次回归）共用源码 SHA256：
`d5f22f33a316237a67c89c0dfc4651896ba3851bc0b0fb3226df361ad6bd91c4`。
每个目录保留结果 JSON、配置、八文件源码清单和移除本机路径的原始日志。
版本：MoveIt core 2.12.4、Panda config 3.1.0、MTC core 0.1.8。旧证据与标签保持不变。

## 任务和场景

launch 直接导入 `scene_manager.DEFAULT_SCENE`，不再复制场景定义。
`panda_link0` 坐标系下：

| 物体 | XYZ 尺寸（m） | XYZ 中心（m） |
| --- | --- | --- |
| table | 0.9, 1.2, 0.05 | 0.65, 0, -0.025 |
| target_cube | 0.05, 0.05, 0.08 | 0.52, 0, 0.04 |
| obstacle_block | 0.12, 0.12, 0.18 | 0.42, 0.30, 0.09 |

顺序为开爪、到预抓取、接近、闭爪、附着载荷、抬升、转运、下降、开爪释放、
分离载荷、撤离、回 home，共十个运动阶段及两次载荷场景转换。
`GenerateGraspPose` 采样四个 yaw；`ComputeIK`、`Connect`、`MoveRelative`、
`MoveTo` 和 `ModifyPlanningScene` 保留原生 MTC 阶段语义。
TCP 沿 `panda_hand` Z 偏移 115 mm，并绕 X 旋转 pi。放置 IK 继承生成的已附着
物体帧，保持抓取变换，而不是把手掌错误地放在物体中心。

具名 `open` 从安装的 SRDF 读取，每指为 35 mm；闭爪目标为每指 24 mm。
仅允许两个指尖链节与载荷碰撞；抬升和下降时允许载荷与支撑面接触。
释放后恢复全部例外，机械臂/载荷与障碍/载荷检查从未关闭。
这些是**规划接触例外**，不证明摩擦保持或真实接触力。

## 独立审计与结果

审计遍历返回解树，检查每个运动及场景转换边界，按机械臂单关节不超过
0.01 rad、每指不超过 0.001 m 加密采样。每个状态均在相应阶段的场景中检查
关节限位、自碰撞和世界碰撞。四段 Cartesian 运动还需满足行程上下界、
加密点离轴误差不超过 2 mm、姿态漂移不超过 0.01 rad。

同时验证双指同步目标、四段带载运动、附着/分离位姿连续、碰撞权限恢复、
规划抬升至少 79 mm、规划放置误差不超过 5 mm、home 误差不超过 0.001 rad。

| 运行 | 判定 | 任务构建与规划耗时（s） | 轨迹点 | 加密状态 | 规划抬升（m） | 规划放置误差（m） | home 误差（rad） |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| manipulation_01 | PASS | 0.540005 | 120 | 557 | 0.100000 | 0.000000 | 0.000097 |
| manipulation_02 | PASS | 0.573975 | 120 | 557 | 0.100000 | 0.000000 | 0.000089 |
| manipulation_03 | PASS | 0.532533 | 120 | 557 | 0.100000 | 0.000000 | 0.000094 |
| 单目标回归 | PASS | 0.283916 | 8 | 39 | N/A | N/A | N/A |
| 障碍回归 | PASS | 0.423438 | 48 | 531 | N/A | N/A | N/A |

耗时包含模型加载、任务构建与规划，不包含二进制编译或最终独立审计。
放置误差显示的零仅为六位小数精度。独立障碍回归阻断直接 transfer，最小采样
世界间隙为 1.550 mm；完整操作基线不声称其障碍阻断了直接路径。

## 复现与边界

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select panda_manipulation panda_manipulation_cpp
source install/setup.bash
python3 scripts/run_mtc_plan_smoke.py \
  --task-profile manipulation --scene-profile baseline --timeout-s 90 \
  --output-dir artifacts/runs/mtc_manipulation_reproduction
```

每次使用新的空输出目录。加上 `--rviz --hold-after-result-s 30` 可查看 MTC
introspection 数据。开发过程曾暴露手掌几何余量不足、放置 IK 帧错误和开爪
目标硬编码错误；这些失败的本地日志保留在 `artifacts/runs`，不属于本冻结样本。

本审计是离散采样，不是扫掠体连续碰撞认证。Gazebo world 对齐、位姿扰动、
Python/MTC 受控对照、传感器输入、轨迹执行、摩擦抓取及真机安全均未由本产物
验证。每个结果中的 `execution_performed` 与 `physical_execution_verified`
均为 false。

API 参考：[MoveIt Task Constructor 抓放教程](https://moveit.picknik.ai/main/doc/tutorials/pick_and_place_with_moveit_task_constructor/pick_and_place_with_moveit_task_constructor.html)。
