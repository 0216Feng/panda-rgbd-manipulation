[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](adaptive_conditioning_cost.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](adaptive_conditioning_cost.zh-CN.md)

# 有界自适应条件代价积分

2026-10-03 开发实现，**WSL Release 构建与单元回归已通过；原生配对诊断未改善
障碍成功率，数值准确性仍未验证**。
此前[扩展距离诊断](../artifacts/baselines/m2_conditioning_barrier_range_v1_20261003/README.zh-CN.md)
未改善自定义目标的障碍成功率。本改动验证另一个工程假设：减少搜索边代价中的
昂贵 Jacobian/SVD 评估，同时保持碰撞检查和返回轨迹审计不变。不宣称已找到
此前失败的唯一原因。

## 实现与局限

默认仍调用 OMPL `StateCostIntegralObjective` 原有边代价。显式启用
`conditioning_adaptive_cost:=true` 时，仅替换边积分，使用
[Boost Gauss-Kronrod](https://www.boost.org/doc/libs/1_83_0/libs/math/doc/html/math_toolkit/gauss_kronrod.html)：
15 点、嵌入规则相对误差估计容差 `0.001`、递归深度最多 3，另检查两个端点。
二叉树工作上限为**每条边 227 次密度评估**；零长度边也必须检查端点才能返回零。

被积函数仍为既有平移 Jacobian 与关节限位密度，沿原有关节空间插值，以原状态
空间边距离换算代价。非有限密度、密度低于一、无效或溢出的长度、超出工作上限
或报告误差超限，均返回无限边代价，不代换成低代价。缓存、单拷贝必须关闭，
自定义目标必须启用；仅支持有界、各关节一个自由度的关节空间。

**嵌入规则误差估计不等于数学上的误差保证。** C++ 测试专门保留窄峰反例：
它可通过误差估计检查，真实积分误差却超过容差。因此不能凭此证明避开奇异点、
无碰撞或连续时间安全，也不默认启用。

碰撞分辨率保持 `0.001`；关节边界、路径约束和碰撞有效性仍委托 MoveIt。
返回轨迹保持不大于 0.02 rad 的细分审计，共同任务质量测量保持 0.01 rad。
这些仍为离散审计，不是连续碰撞证明。算法质量比较必须使用共同细采样代价，
不能仅比较新在线积分。预算、目标、障碍、间隙门槛、近似解规则和默认规划设置
均未放宽。

## 诊断证据

新类型化报告增加积分 schema 1、编译时 `BOOST_VERSION`、模式、边/采样/拒绝
计数和最大已接受相对误差估计。采集器要求回读模式、工作上限、状态代价回调
覆盖，禁止混用优化。旧归档不会因此补获新证据。这些计数不是碰撞采样数；
回调耗时只覆盖密度评估，不包含全部数值积分工作。

C++ 测试源码覆盖解析积分、边反向、零长度、端点/内部、NaN/Inf/低于一、异常、
溢出、无法收敛的误差、估计局限及 1,000 次并发独立评估。新增 10 项与既有 67 项
C++ 测试均通过，另有 7 项 CTest 包装检查通过，后者不重复算作独立用例。
包含研究运行器测试的最终 ROS/Jazzy Python 完整套件 1,127 项通过，耗时 49.75 秒。
共 1,204 个独立 Python/C++ 用例，另 7 个 CTest 包装，共 1,211 项检查。
既有 15 项发布记录及标签也已验证。这些结果仅证明软件回归。

初次 Windows Python 检查有四项既有 POSIX 进程测试失败，原因是 Windows 没有
`os.killpg/getpgid`，不是 Linux 回归结论。随后经审批恢复 WSL 访问，上述原生回归
已通过。随后[十二次原生诊断](../artifacts/baselines/m2_conditioning_integration_v1_20261003/README.zh-CN.md)
复核 357 项源码绑定、30 份类型化报告：两种模式无障碍均 3/3，障碍转运均 0/3。
匹配已到达调用的状态代价回调次数中位减少 16.2005%，不等于耗时或质量提升。
保留全部失败，不新增候选版标签，不修改默认设置。

新的[十二单元协议](protocols/conditioning_integration_v1.json)在无障碍及此前失败的
障碍任务中，配对原版/自适应积分，使用种子 42/71/103、原 3 秒阶段预算、既有碰撞
检查，关闭缓存和单拷贝。运行器保留全部失败，校验源码、Release 对象/二进制、
模型、依赖、模式和类型化计数。这是没有候选版通过目标的开发搜索工作量诊断；
0.01 rad 的共同任务代价不能替代每条边的独立数值一致性测试。

## 候选版前必须验证

在 Ubuntu 中从仓库根目录执行：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select panda_manipulation_cpp panda_manipulation \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
colcon test --packages-select panda_manipulation_cpp
colcon test-result --test-result-base build/panda_manipulation_cpp --all
python3 -m pytest -q src/panda_manipulation/test
# 完整源码/协议提交后，选择尚不存在的输出目录：
python3 scripts/run_conditioning_integration.py \
  --output artifacts/runs/conditioning_integration_v1_20261003
```

先冻结新原版积分/自适应积分配对协议，以及编译/对象/二进制/模型/依赖指纹，
再采集。保留全部失败、数值积分拒绝和近似解；包含此前失败的
障碍、实测间隙与共同代价准确性。依赖原版 OMPL 搜索统计前，单独验证其日志
观测能力。不宣称性能或质量改善、物理执行、完整任务集成、干净环境复现或正式
v1.1.0 门槛通过。
