[English](isolated_software_check.md) | [简体中文](isolated_software_check.zh-CN.md)

# 同机独立源码与全新工作区检查

该诊断建立独立 checkout，以及全新的 build/install/log、HOME、缓存和 colcon 默认配置。
它**不是全新操作系统或容器**，不安装依赖、不启动高权限守护进程，也不进行机械臂
物理试验；仍共享宿主机系统软件包和内核。

v1 实际检查构建三包和新前缀核验通过，随后 pytest 在 `/mnt/c` 截断已删除捕获临时文件
时集合阶段失败。最小探针在挂载盘 3/3 复现 errno 2，Linux `/tmp` 3/3 通过。v2 为每次
检查新建原生 `/tmp` 目录，并在克隆/构建前探测该操作；原 v1 保持 FAILED。这只规避
已观察到的操作，不宣称修复了所有挂载问题。

首次 v2 实际跑完 4588 项 Python：4586 通过、2 项归档结构夹具失败，原因是替换路径后
沿用了旧 world 哈希。合成夹具现用两种不同传感器绝对路径重生成 world 和绑定；生产
world 校验及原始物理归档不改。该 v2 失败保留，修正后另建 checkout/检查，不能覆盖。

## 使用

在已提交且干净的 Ubuntu/WSL 仓库运行：

```bash
python3 scripts/run_isolated_software_check.py \
  --output-dir artifacts/runs/isolated_software_example --jobs 2 --execute
```

不加 `--execute` 只创建绑定计划和空配置目录。每次实际检查都要求新输出路径，失败/
部分结果保留，不覆盖或续跑。

原生临时目录也记录并保留，失败时不静默删除；其中是运行/测试夹具，不是物理证据。

checkout 只读共享本地 Git 对象并锁定准确 detached commit，不共享旧 build/install。
使用独立源码目录也避免按仓库相对路径查找库的测试误用维护工作区旧产物。无网络拉取
或 GitHub 访问。

启动器清除继承的 overlay/搜索路径，使用新 HOME、禁用用户 site，只加载系统
`/opt/ros/jazzy`，限制包及编译并行度。三个包均以 Release 构建并启用测试。构建后只
source 新 install，拒绝意外 overlay，核验三个包的前缀及实际 Python 模块路径，记录
新安装传感器库的哈希，再跑包测试、测试结果检查和已安装合成 ROS 图。

逐阶段日志和监督记录保留退出/取消/清理信息。超时及继承标签的进程归属约束取消，
覆盖编译器和 launch 后代；任一阶段失败都停止后续检查。worker 成功不能覆盖强制
清理、缺少阶段或监督取消。顶层 `result.json` 才是最终结果，不能只看 worker 报告。

## 范围

- 全阶段完成后才允许 `same_host_fresh_workspace_verified=true`。
- `clean_os_verified`、`container_run`、`physical_execution_verified` 始终为 false。
- ROS 图使用合成目标和 dry-run，不证明 Gazebo 接触或相机精度。
- Gazebo Sim 8.11.0 EXACT 不放宽，不支持的版本配置失败。
- 新编译传感器库哈希可以不同于旧登记二进制，应如实记录，不能套用旧指纹或据此
  静默重判旧物理结果。新的物理协议需单独绑定运行身份。
- 前后核验源码身份；旧 build/install 不是回退路径。缺少依赖只报告，不自动安装或跳过。

实现/命令夹具通过不等于实际检查通过，须查看来源绑定的结果和日志。即使实际通过，
也只解决同机干净工作区问题，不关闭[全新环境稳定版门槛](releases/v1.1.0-acceptance.zh-CN.md)。
