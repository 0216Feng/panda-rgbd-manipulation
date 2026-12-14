[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](full_sensor_execution.md) [![简体中文](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](full_sensor_execution.zh-CN.md)

# 完整任务的显式传感器运行身份

同源码实测对：
原生及 Python 均完成任务、物理、回零、有限命令间隙、运行身份和无调试严格
退出，Python 3484 项通过。每后端一次，不是重复可靠性或旧冻结批次；新输入/
世界的后续协议须另行版本化，保留原门槛。

两条开发采集器现支持 `--sensor-implementation stock|serialized`，可选
`--sensor-binding search_path|absolute_sdf`。未指定实现时保留旧世界字节和行为；
显式 serialized 默认绝对 SDF 绑定，复用
新源采集验证
的共享模块。控制快照必须匹配实际派生世界，不能仍与旧基准比较。

显式运行观察要求严格、无界面的原生服务且无调试/附加选项。两条采集器冻结
SDK/插件文件，在既有循环中进行一次只读自有 SDK maps 观察。启动尚无 SDK
日志或传感器映射可等待；错误、被跟踪/停止或变化的身份直接失败，不反复
轮询直到恰好正确。观察与结束后文件检查单列，不改既有五角色执行身份。
这不是运动前安全互锁或连续调试监控，不新增控制节点/ROS 客户端、不加规划
重试、不延长任务预算。

配置记录 `selected_sensor_runtime_before`、世界绑定和基准/派生哈希；结果记录
`selected_sensor_runtime`，物理结果成功不能掩盖此项失败。原生正常任务的严格
健康也要求原 SDK 协作退出及自有组无残留，不只 Stop 确认。历史判定不改，
物理结果与采集/运行身份失败分开。

[声明的双后端开发检查](protocols/full_sensor_normal_pair_v1.json)使用同一份新采集
的冻结 RGB-D 输入、显式项目插件及既有 fixed-runner 的 COMMON/NATIVE/PYTHON
参数，包含原 40 秒累计计算及 240 秒外部期限。它不调度冻结的 20 例，也不
修改旧快照/世界身份；新输入和派生世界不能暗中通过旧协议。每后端一次完整
运行即使成功，也不是重复可靠性或框架排名。仍要求实测轨迹、命令间隙、回零
观察、负载/接触/数值/预算读回和严格退出。新源仅完成上述单次开发对，
正式验收仍 OPEN。
