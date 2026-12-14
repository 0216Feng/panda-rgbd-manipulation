[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](execution_scene_readback.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](execution_scene_readback.zh-CN.md)

# 原生执行场景回读

开发策略 `payload_acm_readback_v1`，显式启用、默认关闭。这是
[v1.1.0 受控对照](releases/v1.1.0-acceptance.zh-CN.md)的前置条件，不是正式验收通过。

源码分离的真实检查
保留两次开发失败及一次完整的 27 次回读物理通过。
独立组合有限性复验
增加溢出拒绝，并在自身源码上重新核验完整物理任务。

## 检查约定

- 每次场景更新获应答后、每条控制器命令记录前，读取 `/get_planning_scene`。
  单次总墙钟预算两秒，显式检查 50 ms 调度余量；最多 64 次读取。
- `target_cube` 只能在世界或附件中有一个所有者，不能同时存在；拒绝外来附件、
  缺失或重复所有权以及 REMOVE 记录。
- 要求完整的 50 x 50 x 80 mm 已知盒体、有限且单位化的四元数和一致的坐标系。
  比较物体与 primitive 位姿的组合变换：位置容差 1 um，角度容差 1e-5 rad，
  支持四元数正负等价。
- 附件必须使用 `panda_hand`，touch links 集合与原生计划一致，不允许重复。
  不增加接触连杆或碰撞许可。
  计划中的空集合合法：真实原生快照使用显式手指 ACM 项，而非隐式 touch links
  许可。预期和实际的空/非空集合不一致仍拒绝。
- 使用 MoveIt `getAllowedCollision` 按名字比较许可，不受顺序或省略全拒绝行的
  影响。默认项必须相同，涵盖两个快照的所有名字；拒绝格式错误和许可变化，
  包括显式拒绝被允许接触的默认项替代。对角线原始标志另行比较，布尔 ROS
  快照不证明回调谓词。依据
  [MoveIt 2.12.4 实现](https://github.com/moveit/moveit2/blob/2.12.4/moveit_core/collision_detection/src/collision_matrix.cpp)。
- 保留原始范围内 ROS YAML 快照（浮点数 17 位有效精度）、阶段、顺序、墙钟耗时、判定和差异。
  Python 独立回放核验快照及紧邻命令的检查顺序，不只相信原生 match 标签。
  检查失败则停止后续命令。

## 复现

先以 Release 编译并安装两个包，提交源码，source ROS 和 install，再执行独立
fresh-world 开发检查：

```bash
python3 scripts/run_mtc_gazebo_smoke.py \
  --output-dir artifacts/runs/native_scene_readback_smoke \
  --native-services --require-clean-shutdown --observe-home-feedback \
  --grasp-candidate-policy shared_palm_v1 \
  --gripper-command-policy shared_hand_goals_v1 \
  --gripper-execution-policy shared_hand_execution_v1 \
  --verify-execution-scene
```

安装的可执行文件必须与绑定源码的 Release 构建在经核验的 CMake RPATH 去除后
一致。成功还需十段控制器运动、独立物理抬升及直立放置、终态后 home 反馈和
正常退出。每次尝试独立绑定源码，失败同样保留。

## 边界与下一门槛

这是离散服务响应检查，不是事务锁或连续碰撞证明。快照不包含关节反馈及其他
世界几何，其既有审计仍独立进行。预期附件变换来自计划，不是实测接触或 TCP 标定。

Python 当前会在接近及释放撤离期间移除世界中的目标；原生 MTC 保留目标并按
阶段设置手指/支撑 ACM 许可。两者接触策略**尚未匹配**。下一步用真实快照设计
共同的保留目标、分阶段许可策略，验证两个后端，再冻结完整任务对照矩阵。
单次 smoke 不能证明可靠性或完成 v1.1.0。
