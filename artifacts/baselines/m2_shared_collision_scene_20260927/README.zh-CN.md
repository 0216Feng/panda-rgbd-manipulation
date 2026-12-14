[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# 共享静态碰撞场景检查点

采集于 2026-09-27。Python 与原生 MTC 已共享**静态碰撞几何和碰撞机器人模型**，但这不是完整任务受控性能对照，也不是 MTC 执行结果。

| 检查 | 结果 | 验证范围 |
| --- | ---: | --- |
| Python 精确场景回读 | 3/3 | 三类挑战场景，每类九个 box 和一个地面 plane |
| 地面与所有权探针 | 3/3 | 每类四次地面测试；附着体与任务 ACM 经 2.5 秒重复发布仍保留 |
| 旧场景回归 | 1/1 | 辅助障碍物与 diff/full-state 附着体语义 |
| 当前源码原生 MTC 规划 | 3/3 | 十运动阶段任务，1,926 个密集审计状态；不执行 |
| 默认 RGB-D 物理回归，180 秒预算 | 3/3 | 接触抬升、直立放置和完整 Python 任务；**simplified** 场景 |
| 较早物理诊断，120 秒预算 | 0/1 | 回原位期间超时；单独保留，没有删除 |
| 软件与安装后图检查 | 通过 | 522 项 colcon 报告测试，零错误、失败、跳过；合成图与 C++ 遥测 |

物理回归分别耗时 109.2、121.6、105.7 秒，平均抬升 0.1272 米、平均放置误差 1.3 毫米、最终倾角接近零。三次样本的 Wilson 95% 成功率区间仍很宽：**43.9–100.0%**。不能据此宣称大样本可靠性、性能提升或精确场景物理验收。MTC 所选转运分支的直线未受阻，不形成新增绕障证据。

## 所有权与模型检查

`scene_profile:=gazebo_world` 显式导入与 MTC 相同的冻结 SDF，包括桌腿、底座、辅助障碍物。保留 SRDF ACM，仅合并底座/base 安装接触对，且只发送一次。全部场景几何消息设置 `robot_state.is_diff=true`，不能清掉任务附着体或覆盖后续任务 ACM。静态目标纳入场景仅用于检查，执行时由任务维护移动载荷；合成目标参数仍须与 SDF 对齐，或使用 RGB-D。

探针通过参数服务读取**实际运行的** MoveIt URDF，检查 world/base FK 的 Z=0.72 米，哈希十个已安装碰撞 mesh。碰撞 URDF/关节哈希 `142f738dc6c34753c1fc965c84b94bcb798f5984c015f1992ad34f1af1c01166` 与 MTC 一致，但**没有比较规划配置**。四次球体有效性请求从两侧测试实际地面；临时附着体和窄任务许可经持续发布仍存在，之后移除并恢复原 ACM。探针不命令机械臂运动。本模式是初始轴对齐 SDF box/plane 快照，不代表通用 SDFormat、实时 world 状态或传感器场景等价。

## 来源与失败留存

[机器记录](cohort_summary.json)保存源码指纹：

- 回读文件夹：123 文件，`d0816ec307141995d328e2ea499efbdc9397d26ab65d48c9115285fd6b5ad5d1`。
- MTC 文件夹：13 个运行时文件，`c501e7551286b153a0fd5ea76c661945b3408eac29378680a89dea106ced46e7`。
- `physical_180s`：121 文件，`68eec954232dd38795fd76806853aeafa5871fad7491c42654a8f510e1159893`。
- `diagnostic_timeout_120s`：先前源码 `ec79ea4a370c17a965291d0eb19a78785e66f5cb84f0a5a1629c2f7d6f72bc9b`。其 runner 和遥测测试对应 `v1.1.0-rc.6`，其余输入对应本增量运行时边界，不与新源码、新预算批次合并。

汇总指纹覆盖的文件集合不同，逐一核对共享文件哈希。MTC 文件夹保留 world 原始字节及生成器空白；日志仅替换本机仓库/home 路径。对应发布 manifest 将运行时源码边界与后续打包、测试变更分开记录。此前 rc.6 产物保持不可变。

首轮原报告称夹爪 action 未就绪，但日志证明控制器已激活、夹取与释放成功，超时前正在 `Executing return_home.`。过期 `WAITING` 文本不代表基础设施失败。修正后的 runner 优先报告任务自己的最新规划/执行活动，不把 pipeline verdict 当作独立物理验证；原报告没有重写。

## 复现与后续

精确场景启动与三类回读协议见 [shared_collision_scene.zh-CN.md](../../../docs/shared_collision_scene.zh-CN.md)。独立的默认场景物理回归使用新目录运行：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/run_gazebo_physics_benchmark.py \
  --trials 3 --rgbd-perception --timeout-s 180 \
  --csv artifacts/runs/shared_scene_regression/physical.csv \
  --markdown artifacts/runs/shared_scene_regression/physical.md \
  --svg artifacts/runs/shared_scene_regression/physical.svg \
  --log-dir artifacts/runs/shared_scene_regression/logs
```

公平对照仍须统一机械臂/手指起点、TCP/候选家族、目标点、规划参数、碰撞分辨率、预算与阶段门槛，再增加配对重复、扰动任务和失败留存。MTC 传感器输入、控制器/接触执行及独立物理验证仍待完成。本前置增量不代表 M2 完成，也不替代冻结 v1.0 验收。
