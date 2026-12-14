[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](shared_sensor_runtime.md) [![简体中文](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](shared_sensor_runtime.zh-CN.md)

# 共享传感器运行与 RGB-D 源

首个实测源
通过十个原始匹配观察、项目 SDK 库真实 maps、TracerPid 为零、零动作及严格
退出。Python 3465 项通过。仅是一个新静态控制源，不是正常完整任务或稳定版
资格。

v4 SDK 诊断
确认了项目插件实际加载和首次夹爪准入，但没有取得完整抓放资格。此前验证的
选择、环境、真实 maps 和派生 SDF 函数现位于 `sensor_runtime.py`，旧诊断接口
委托使用，不改变其策略。

`capture_controlled_rgbd_snapshot.py --sensor-implementation serialized` 默认
使用绝对 SDF 绑定；默认仍为系统库，若不显式绑定则保留原世界字节。几何/
相机/物理及其余 XML 内容与插件文件名单独核对。本次只冻结 SDK 可执行文件
和所选传感器库，不宣称识别了全部已安装依赖。

无动作采集仍有原 120 秒上限，要求十个原始匹配的 RGB-D 位姿/诊断观察，原
header 新鲜度、输入哈希、标定、稳定性及发布者规则不变。三个既有控制器
spawner 正常结束时，保留最新十个有效观察，避免初始化中途关闭；这是日志
完成门槛，不是新增运动准入 RPC。不新增 action client/publisher 或抓取任务。
冻结输入重用仍明确不是新检测，姿态仍来自已知直立盒先验，不是视觉 6D。

Stop 前，只读自有 SDK 检查要求唯一直接 gzserver 启动 PID、预期父进程/进程
组/可执行文件/分区、稳定启动时刻，以及读取真实 maps 前后 TracerPid 都为零。
错误/重复/删除库、SDK/插件文件变化或被跟踪/停止/死亡进程均拒绝。检查不发
信号、不使用调试包装、不授予附加权限。

采集成功另须 Stop 确认、原五秒 SDK 协作退出、启动健康正常、自有组无残留、
文件未变且日志无操作动作。保留原直接文件日志方式。失败采集中的合法快照
不能单独作为合格输入，须连同 source result/config/runtime 证据判断。
[首个声明采集](protocols/shared_sensor_rgbd_source_v1.json)与旧诊断世界分开，不因
采集而授予完整任务、重复可靠性或稳定门槛。两条正常后端采集器现通过显式
选项接入共享选择/身份，见[完整任务接入](full_sensor_execution.zh-CN.md)；新源上
的首个完整任务对
已通过开发读回，重复完整任务/稳定版资格仍待完成。
