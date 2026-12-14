[English](clean-wsl-preflight.md) | [简体中文](clean-wsl-preflight.zh-CN.md)

# 独立 Ubuntu 24.04 用户环境预检

该页记录历史预检。v1.1.0 已在独立 Ubuntu 24.04.5 用户环境中完成四包构建和测试。[发版结论](releases/v1.1.0-status.json)

本地验收使用单独注册的 WSL2 Ubuntu 24.04。它与开发机共享 Windows 主机和 WSL 内核，但不复用开发发行版的软件包数据库、库、用户目录或 ROS 安装。这不是 Docker，也不是另一台物理机器。不要在日常使用的 Ubuntu 内执行以下安装阶段。

在 PowerShell 使用官方 WSL 目录。名称和目录必须未被占用；预检有意只允许名为 `PandaJazzyAudit` 的专用实例。已有实例不重复安装。动态虚拟磁盘按需增长，直至设定的上限。

```powershell
wsl --install Ubuntu-24.04 --name PandaJazzyAudit --location "$env:LOCALAPPDATA\PandaJazzyAudit" --vhd-size 64GB --no-launch --web-download
$file = (Resolve-Path scripts/diagnostics/clean_wsl_preflight.sh).Path
$linux = (wsl -d PandaJazzyAudit -u root -- wslpath -u "$file").Trim()
wsl -d PandaJazzyAudit -u root -- bash "$linux" inventory
wsl -d PandaJazzyAudit -u root -- bash "$linux" repository
wsl -d PandaJazzyAudit -u root -- bash "$linux" resolve
```

第一阶段要求没有既有 Jazzy 安装并固定原始软件包清单。第二阶段核对指定版本官方 Noble 仓库引导包的 SHA-256，再启用签名仓库。第三阶段只模拟依赖解析。失败尝试留在专用发行版私有的 `/var/tmp/panda-jazzy-clean-preflight`，不删除记录、不重做已完成阶段。Windows 上的源目录不用作构建或安装前缀。参考 [ROS 官方 Jazzy 安装说明](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)。

**SDK 固定。** 主仓库的实际 vendor 包包含 Gazebo Sim 8.15.0，不符合工程对 8.11.0 的精确要求。`probe_clean_ros_snapshot.py 2026-04-13` 验证了官方快照签名、包索引和 vendor 包内容，确认该快照含 8.11.0 与匹配的 MoveIt Core。将探针输出的私有目录作为 `clean_snapshot_packages.sh resolve` 的第二个参数；审核固定解析清单后才能执行 `install`。独立 APT 配置不让主 ROS 源混入解析。参考 [ROS 官方快照说明](https://raw.githubusercontent.com/ros2/ros2_documentation/jazzy/source/Installation/Snapshot-Repository.rst)。

安装中断后先确认没有 APT 或 dpkg 进程。`clean_snapshot_packages.sh resume <中断尝试目录>` 核对原清单，完成已解包项的配置，只允许剩余依赖沿用冻结版本，并禁止重新下载。结束后逐项检查原清单版本和安装状态；不会改写中断记录，也不靠该次退出码判通过。

依赖安装完成后，在专用实例用 `clean_wsl_checkout.sh checkout <40 位提交> <挂载的仓库路径>` 将 Git 对象复制到普通用户的 Linux 原生目录，再用 `clean_wsl_checkout.sh rosdep <40 位提交>` 检查项目依赖。该阶段沿用快照匹配的 rosdep 规则及独立 APT 配置，并显式安装 Linux 调试器测试需要、但没有 rosdep 键的 `gdb`。`run_clean_wsl_build.sh <40 位提交>` 在专用实例运行受监督构建、前缀校验、自动化测试和安装后的 ROS 图。

2026-11-24 仅用缓存完成中断恢复：逐项确认原清单的 1,358 个版本，`dpkg --audit` 为空，已安装 Gazebo 的 CMake 配置实测为 8.11.0。第一次安装仍保留为中断。源码 `58d7ac52` 通过了快照固定的 rosdep 检查，没有跳过依赖键；原先把 colcon 构建类型 `ament_python` 误填成了 rosdep 构建依赖，现已指向实际使用的 setuptools。

**预检通过不等于门槛 5 关闭。** 仍需安装声明的依赖，从冻结提交的独立检出构建全部三个包，保留 Gazebo SDK 精确版本要求，运行自动化测试和安装后的 ROS 图，并将证据与源码、软件包绑定。版本不可得时，不复用开发机二进制，也不放宽要求。
