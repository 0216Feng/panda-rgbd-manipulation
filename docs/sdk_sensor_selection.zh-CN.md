[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](sdk_sensor_selection.md) [![简体中文](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](sdk_sensor_selection.zh-CN.md)

# SDK 传感器选择诊断

## v1 结果

原始 v1 矩阵
因采集器库名识别缺陷停止，保留 1 FAILED / 7 UNRUN。SDK 正常退出，但实际库
选择及完整夹爪动作均未确认，不授予候选资格。须另开修正后的 v2，不能重判
或替换旧行，也不能补造缺失 maps 快照。

## v1 设计

原生候选
已通过替代工作线程 Stop 检查，尚未取得实际 SDK 世界资格。
[冻结八例设计](protocols/sdk_sensor_selection_v1.json)以 ABBA/BAAB 交替顺序对比
四个原始、四个串行保护世界。均使用相同扩展 MoveIt 图、保留的闭合/张开客户端、
世界字节、30 秒预热下限、60 秒就绪及 20 秒观察，不执行手臂或物体任务。

诊断命令默认 `--sensor-implementation stock`；`serialized` 要求可选库已构建。
仅对子启动环境前置 `GZ_SIM_SYSTEM_PLUGIN_PATH`，不加全局 hook、不改系统安装
或启动默认值。启动前冻结 SDK/插件字节；真实自有 SDK 的 `/proc/maps` 须只含
所选传感器库且哈希一致，不能回退原始库或同时加载两种实现。所选插件及已
加载 ROS 库在退出后也必须保持不变。

公共可执行输入清单现覆盖新可选包及 `.cc`/`.hh` 文件；历史清单和判定不改。
运行器还要求与此前测试准确一致的候选子树和二进制哈希。重建/不同候选须另开
声明实验，不能覆盖原行。保留 Stop 确认、原五秒协作退出、仅失败时身份核对
附加及自有进程有界清理。

逐例保留失败。缺结果/归属/maps/Stop/清理，或源码/运行文件变化，则停止后续
矩阵，不替换样本。这是带仪器的 SDK 集成诊断，不是根因因果证明、完整任务
修复、无调试资格、可靠性百分比或正式物理验收。即使全绿也不能证明历史间歇
挂起已消除。完整 v1.1 门槛仍 OPEN。

## v2 结果

v2 矩阵
因候选选择失败停止：stock_01 SUCCESS、serialized_01 FAILED、六个 UNRUN。
虽然请求了子进程搜索路径，SDK 实测仍加载系统库，门槛拒绝了该回退。两个 SDK
正常退出，不算测试或通过候选库资格。下一步另开显式 SDF 绑定协议。

## v2 修正

独立 [v2 设计](protocols/sdk_sensor_selection_v2.json)保持世界、图、两个夹爪目标、
预热/观察、八个位置、二进制固定值、退出及清理期限不变。采集器现识别插件
别名及准确的版本化 Gazebo 8 库名家族，仍要求与所选真实路径、预检哈希一致。
删除、重复、错误或变化的库仍失败；不匹配信息保留实测传感器路径。新增符号
链接及版本化真实 maps 回归夹具覆盖 v1 缺陷。v1 不续跑、不重判、不混算，
v2 结果在上方单独保留，不替换样本。

## v3 显式绑定

v3 实测：
八例全部尝试，七例通过，末例在控制器激活前夹爪目标被拒。SDK 均正常退出，
实际 maps 确认四个系统库、三个候选库世界，不包括末例。未复现 SDK 挂起或
证明可靠性改善。下一步修复派发前控制器就绪，不替换/重判或授予正式门槛。
Python 3400 项通过，完整任务资格仍 OPEN。

[v3](protocols/sdk_sensor_selection_v3.json)的原始/修复两组均使用
`--sensor-binding absolute_sdf`，只在输出副本中将唯一世界级 Sensors 插件文件名
改为所选库绝对路径。保留不可变基准世界哈希，分别记录派生原始字节哈希；将
文件名恢复后，规范化 XML 须与基准完全一致，包括其余插件、几何、位姿、相机、
物理及注释。不宣称派生世界原始字节与基准相同。

这利用 Gazebo Common 的[绝对库查找](https://github.com/gazebosim/gz-common/blob/gz-common5_5.8.0/src/SystemPaths.cc)，
不依赖搜索路径优先级，最终仍以自有 SDK maps 和文件哈希为准。图、两个夹爪
动作、八例顺序、二进制固定值、原时序/清理门槛不变，不加全局 hook、不改
基准世界。v1/v2 失败/不完整批次分开保留，v3 保留原失败，不授予完整任务、
新感知快照或稳定版物理资格。

## v4 启动准入

v4 完整证据
确认八例 active 准入/库选择/夹爪动作。候选 SDK 四例正常退出，系统库三例
正常、一例退出挂起，原生传感器停止堆栈保留。整体捕获仍 7 SUCCESS / 1 FAILED。
Python 3431 项通过，不授予完整任务、无调试、普遍可靠性或稳定版门槛。

独立 [v4 矩阵](protocols/sdk_sensor_selection_v4.json)保留 v3 八个位置、二进制
固定值、显式 SDF 和原时序门槛，仅在子节点首次关闭前加入
[active 控制器读回准入](hand_startup_admission.zh-CN.md)，不新增动作重试，不改
波形或容差。v3 原拒绝仍 FAILED。本轮完成的诊断不能单独授予完整任务、无调试
或稳定版验收。
