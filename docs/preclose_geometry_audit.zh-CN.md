[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](preclose_geometry_audit.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](preclose_geometry_audit.zh-CN.md)

# 抓取前相对几何诊断

冻结采集发现指令
开爪下有 12/24 个手指干涉被接近阶段权限屏蔽，而初始开爪下为 0/24；不宣称物理改进。

本项是开发诊断，不是正式验收或物理可靠性批次。源码 `6ea236b` 的冻结 8 N
运行在闭爪前停止：目标移动 6.2 mm，超过未修改的 2 mm 稳定门槛。闭爪前已有
双指接触标志，尚不能据此认定唯一物理原因。

预声明只读矩阵为 24 个 `shared_palm_v1` 变换 × 两个对称手指位置（指令开爪
35 mm、初始开爪 40 mm）× 两个私有接触阶段（`READY_WORLD`、`APPROACH_WORLD`），
共 96 行。使用与 Python launch 相同的项目 Gazebo URDF、Panda 碰撞网格和
语义模型，绑定展开 URDF/SRDF、网格哈希、干净 Git 源码、Release 编译参数、
目标文件及安装可执行文件。不启动控制器、Gazebo、IK 或规划服务。MoveIt
全机器人碰撞检查保留有界碰撞对和穿透深度，源场景必须保持不变。

机械臂固定在标准 home，分别变换目标盒以精确重现各候选的手爪/目标相对几何。
这只隔离局部几何干涉，诊断中的目标在 world 下不一定直立；不能证明抓取可达、
桌面/障碍间隙、连续接近有效性、接触力、动态稳定或物理任务成功。允许接触的
结果与未屏蔽结果比较，不作为物理成功评分。接触截断、矩阵缺行和源码/构建
变更均使证据检查失败，不预设碰撞结论或策略改动。

完成 Release 构建并提交干净源码后：

```bash
python3 scripts/run_preclose_geometry_audit.py --output artifacts/runs/preclose_geometry_v1
python3 scripts/run_preclose_geometry_audit.py --output artifacts/runs/preclose_geometry_v1 --verify
```

先冻结结果，再修改准入或候选选择。后续物理采集须绑定独立干净源码并保留旧
失败。此诊断不修改候选清单、夹爪指令或任何安全门槛。
