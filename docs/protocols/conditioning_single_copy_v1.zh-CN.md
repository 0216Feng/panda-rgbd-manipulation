[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](conditioning_single_copy_v1.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](conditioning_single_copy_v1.zh-CN.md)

# 单拷贝计算 V1

2026-10-03 在原生批次前预声明。[机器协议](conditioning_single_copy_v1.json)是新
诊断，不修改已失败的[缓存研究](../../artifacts/baselines/m2_conditioning_cache_ablation_v1_20261002/README.zh-CN.md)。

本机 MoveIt 2.12.4 的 RobotState 有拷贝构造而无移动构造。当前回调先复制请求
初始状态，再将转换后的局部状态按值传入；`std::move` 不能消除第二次拷贝。
可选路径直接计算回调自有状态，共用计算核心保持 update/Jacobian/SVD/策略
操作不变；独立轨迹审计仍持有按值副本。不引入共享可变 RobotState、变换工作区、
量化或碰撞/审计缓存。

## 冻结矩阵

- 基线无障碍与此前失败的基线障碍任务。
- 两模式都使用 RRTstar 自定义目标；种子 42、71、103。
- 两种拷贝模式，交替顺序平衡，共 **12 次尝试**。
- 缓存容量零；阶段 3 秒、任务 14 秒、采集 40 秒、工作进程 100 秒。
- 两模式使用同一新构建的 Release 二进制（`-O3 -DNDEBUG`，不启用 fast-math）。
  绑定生成的编译命令、对象文件和安装产物，每轮前后核验，拒绝来自其他工作区
  的 ROS 安装前缀。
- 碰撞分辨率、阶段终点、路径长度停止设置、代价权重、关节边界及硬约束设置
  保持不变；没有重试或回退。
- 每第 256 次优化计算在更新局部缓存前独立运行原按值路径。指标任一字段不一致
  就使请求失败，禁止输出正例轨迹。回读实际模式、重算与差异计数，参考计算
  开销仍计入耗时。

## 判定与边界

要求完整源码/安装产物/模型绑定，无一致性、原生或工作进程故障；至少 15 对阶段
均值、指标耗时中位降低至少 5%，且任务规划成功率不下降。15 对下限根据此前
绑定源码诊断预先确定：每个配对种子无障碍有三阶段，障碍失败前有两阶段。
未进入的阶段保持缺失，不能计为零。旧缓存研究的 25%/18 对目标仍失败且不修改。

保留全部失败和 5 mm 障碍间隙结果，无障碍间隙不适用。即使种子相同，墙钟
预算下搜索状态集合也可能不同；嵌套计时不能相加，也不是 CPU 利用率。本小样本
计时诊断不能证明因果、普遍质量、物理成功、干净环境复现或正式 v1.1.0 通过。
证据产生前默认模式不变。运行前源码/协议必须提交且工作区干净，输出使用新的
Git 忽略目录。
当前开发构建被发现没有优化标志，因此本批次在采集前明确选用 Release。此前
没有采集编译配置，不能把旧批次耗时与本批次比较。编译命令和产物哈希只绑定
本机构建，不能证明干净环境复现，也不能证明所有上游库的编译选项。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select panda_manipulation_cpp panda_manipulation \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
python3 scripts/run_conditioning_single_copy.py \
  --output artifacts/runs/conditioning_single_copy_v1_20261003
```
