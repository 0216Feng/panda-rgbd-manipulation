[English](ompl_response_timing.md) | [简体中文](ompl_response_timing.zh-CN.md)

# 严格 OMPL 响应时间律

`strict_ompl_geometry_timing_v2` 让 OMPL 规划响应适配器使用已有共享执行几何参数：
路径容差 `0.00001`、重采样间隔 `0.02 秒`、最小角度变化 `0.000001`。
请求的速度/加速度比例及所有规划/计算预算不变。

支持的顺序为 `ValidateSolution -> AddTimeOptimalParameterization -> ValidateSolution`，
之后可选 `DisplayMotionPath`。前一次检查几何结果，后一次检查定时后的结果；
私有服务器还保留已有的路点间碰撞检查。这些是离散检查，不是连续碰撞或实机
安全保证。

MoveIt 文档说明 TOTG 可能在路径容差内改变路点，因此需要额外碰撞核验。
[官方说明](https://moveit.picknik.ai/main/doc/examples/time_parameterization/time_parameterization_tutorial.html)、
[适配器实现](https://moveit.picknik.ai/main/api/html/add__time__optimal__parameterization_8cpp_source.html)。
本机 Jazzy 参数头文件提供 `ompl.totg.path_tolerance`、`ompl.totg.resample_dt` 和
`ompl.totg.min_angle_change`；此前默认值为 `0.1 / 0.1 / 0.001`，与项目严格执行
时间律不同。

已观察到适配后轨迹与辅助障碍物接触的失败，但这不能证明时间参数化是唯一
原因，几何采样也可能影响结果。前后检查有助于区分失败阶段；可靠性是否改善
仍需新的同源物理试验。

私有服务器在启动和每次 PLAN 查询前核对实际参数及适配器顺序。参数缺失或改变
是配置/请求失败，不作为允许推进另一种子的几何拒绝。两个共享接触采集器均独立
解析启动配置记录；记录仅证明参数配置，不证明执行或路径无碰撞。

Python Gazebo/MoveGroup 和原生 MTC 启动配置使用同一辅助函数；未知响应适配器
直接拒绝。历史源码/构建及其指标继续分开，不将既有成功归功于此变更。

## 显式边采样分辨率

V2 对 Panda 机械臂的 `longest_valid_segment_fraction` 设置 `0.0001` 上限；
已有更小比例保留，非法或非正值直接拒绝。原生启动文件原先的 `0.001` 覆盖不再
替换共享设置。这是状态空间范围的无量纲比例，不是以米表示的笛卡尔间隙。
更细采样可能增加碰撞检查成本，原规划期限、种子数量和路径长度上限均不变。
[MoveIt 配置语义](https://moveit.picknik.ai/main/doc/examples/ompl_interface/ompl_interface_tutorial.html)。

私有服务器启动时核验已加载规划器管理器的组配置，每次 PLAN 前再检查所选规划器
配置；缺失或更粗的设置是配置错误。记录同时报告 ROS 参数和管理器组设置，
不冒充内部状态空间实际步长采样，也不构成连续碰撞保证。两个采集器对新采集要求
V2 记录，V1 证据继续作为历史 V1 数据。

此改动针对连接拒绝及适配后碰撞，确切成因和可靠性是否改善仍需新的受控运行证据。
它没有解决或关闭控制器时间戳冲突检查。
