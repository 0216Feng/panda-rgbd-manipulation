[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](reproduction.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](reproduction.zh-CN.md)

# 复现与软件 CI

## v1.3.0 规划验证

[发版说明](releases/v1.3.0.zh-CN.md) · [验收记录](releases/v1.3.0-acceptance.zh-CN.md)

在仓库根目录使用 Python 3.12 从公开数据复算[验收判定](releases/v1.3-dual/README.zh-CN.md)并校验[离线演示](releases/v1.3-dual/explore.html?raw=1)，无需启动 ROS。

~~~bash
python3 -B scripts/verify_v130_planning.py
python3 -B scripts/verify_v130_supplement.py
python3 -B scripts/diagnostics/plot_optimizer_study.py --check
python3 -B scripts/render_v130_planning.py --check
~~~

在下面的 ROS Jazzy 环境中，可单独体验一个障碍任务。两个规划选项默认关闭。下面的命令开启加速内核和分阶段策略，使用独立的输出目录，仅计算轨迹。将模式改为 `--mode upstream` 并更换输出目录即可运行标准 RRTConnect。

~~~bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --parallel-workers 2 --cmake-args \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DPANDA_FAST_SOFT_COST=ON -DPANDA_FEASIBLE_FIRST=ON \
  -DPANDA_SERIALIZED_SENSOR_BOUNDED_RENDER_DEFERRAL=ON \
  -DPANDA_BUILD_MOVE_GROUP_LIFECYCLE_FIX=ON -DPANDA_NATIVE_CLOCK_RECOVERY_PROBE=OFF
source install/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
mkdir -p artifacts/runs
demo=$(mktemp -d artifacts/runs/v13-demo.XXXXXXXX)
python3 -B scripts/run_conditioned_ompl_smoke.py \
  --output "$demo/staged" --mode objective --planner-id RRTConnectkConfigDefault \
  --seed 42 --task-profile multistage --joint-fixture wide --scene-profile barrier \
  --planning-budget-s 3.0 --planner-objective path_length --planner-log-level info
grep -E 'FEASIBLE_FIRST_V1|FINAL_STAGES_V1' "$demo/staged/launch.log"
~~~

若要求完整规划接口在 3 秒内返回，可给求解器 2 秒并在返回时检查时限和净空。运行下列命令会在新目录保存结果与 `admission.json`。检查未通过时返回非零退出码。

~~~bash
python3 -B scripts/run_budgeted_planning.py --output "$demo/timed"
~~~

[优化型规划器与预算曲线](releases/v1.3-optimizers/README.zh-CN.md)

## v1.2.0

发布验证使用 Ubuntu 24.04.5、ROS 2 Jazzy、Gazebo Sim 8.11.0、MoveIt 2.12.4、MTC 0.1.4、OMPL 1.7.0。ROS 滚动更新可能改变 SDK 版本。优先使用 Dockerfile 中的 2026-04-13 签名快照。以下原生安装步骤要求已有匹配版本。

```bash
python3 scripts/verify_release_records.py
python3 scripts/verify_v110.py
python3 scripts/verify_v120.py
docker build -t panda-v120 .
docker run --rm -v "$PWD/.git:/workspace/.git:ro" panda-v120 bash -lc 'SKIP_PHYSICAL=1 bash scripts/run_release_candidate_validation.sh'
```

在锁定环境中完整构建时使用以下选项。演示和软件检查不计入正式批次。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DPANDA_BUILD_MOVE_GROUP_LIFECYCLE_FIX=ON -DPANDA_SERIALIZED_SENSOR_BOUNDED_RENDER_DEFERRAL=ON -DPANDA_NATIVE_CLOCK_RECOVERY_PROBE=OFF
colcon test --base-paths src --return-code-on-test-failure
colcon test-result --verbose
source install/local_setup.bash
python3 scripts/check_ros_graph_smoke.py --timeout-s 45
```

## 运行三种动态横穿

使用上面原生构建的干净检出和普通用户账户，选择未使用的输出目录。前两条 Python 命令只做无动作预检和回放。每次 `next` 执行一项无界面仿真。出现拒绝即停并保留目录。最后两条命令复算结果并检查 102 个内存反例。

```bash
set -e
mkdir -p artifacts/runs
lock=artifacts/runs/dynamic-simulation.lock
screen=artifacts/runs/v120-screen
python3 -B scripts/run_v12_preflight.py --output artifacts/runs/v120-preflight
python3 -B scripts/run_v12_preflight.py --replay artifacts/runs/v120-preflight
python3 -B scripts/diagnostics/probe_obstacle_witness.py --directory artifacts/runs/v120-contacts
python3 -B scripts/diagnostics/probe_crossing_shutdown.py --directory artifacts/runs/v120-shutdown --lock "$lock"
python3 -B scripts/run_dynamic_series.py register --directory "$screen" --lock "$lock"
for trial in 1 2 3; do
  python3 -B scripts/run_dynamic_series.py next --directory "$screen" --lock "$lock" || break
done
python3 -B scripts/diagnostics/report_dynamic_series.py "$screen"
python3 -B scripts/diagnostics/challenge_dynamic_screen.py "$screen"
```

[发版说明](releases/v1.2.0.zh-CN.md) · [验收规则](releases/v1.2.0-acceptance.zh-CN.md) · [横穿结果](releases/v1.2-crossings/README.zh-CN.md)

## 公开测试与本地回放

v1.2 运行版本使用完整本地归档通过 8,980 项软件检查。公开检出不包含未经整理的历史原始采集。单元测试使用仿真几何夹具、事件签名摘要及合成输入，依赖私有原件的 341 项历史回放会明确报告跳过。验证历史原件时将 `PANDA_REPLAY_BASELINES` 指向完整的本地基线目录。指定后若缺文件会报错。Git 身份校验需要 Git 检出，GitHub 自动生成的 ZIP 不含提交对象。

`python3 scripts/verify_v110.py` 独立核对公开发布文件、全部试验分母、分组门槛、规划失败及媒体摘要。它不启动 ROS，不能代替原始轨迹回放或 160 项执行。

## 支持环境

- Ubuntu 24.04 + ROS2 Jazzy，包括 WSL2 Ubuntu。
- 所有命令均从完整仓库根目录运行，不要在仅包含转发脚本的目录运行。
- 安装脚本仅在 apt 与首次 rosdep 配置时使用 sudo，不修改 shell 启动文件。
- 物理成绩来自 Gazebo Harmonic 仿真。

## 原生安装

```bash
WORKSPACE_DIR="$PWD" bash scripts/setup_wsl_ros2_jazzy.sh
source /opt/ros/jazzy/setup.bash
source install/setup.bash
SKIP_PHYSICAL=1 bash scripts/run_release_candidate_validation.sh
python3 scripts/check_ros_graph_smoke.py
bash scripts/run_rgbd_markerless_pick.sh
```

首条命令安装依赖并在当前 checkout 中构建。依赖下载或安装失败会立即停止，修复错误后再重试；rosdep 失败后不会伪装成构建成功。

如需外部 workspace，可省略 `WORKSPACE_DIR` 使用 `$HOME/robot_ws`，或显式指定路径。源码位置由脚本自身确定，`REPO_SOURCE_DIR` 可用于覆盖。脚本不会替换指向其他 checkout 的既有链接，也不允许把外部 workspace 建在源码目录内部。

## Docker 与 devcontainer

```bash
docker build -t panda-manipulation:dev .
docker run --rm -it panda-manipulation:dev bash
```

镜像中的 `/workspace` 是项目根目录。构建后运行软件验证，并 source `/workspace/install/setup.bash`。镜像安装无界面 CI 实际使用的依赖，任何安装失败仍会使构建失败；`ament_python` 已由 ROS 基础包提供。由于部分公开 Jazzy apt 快照不发布 `ros-jazzy-moveit-servo`，容器 rosdep 明确排除可选的 `moveit_servo` runtime；Servo 演示仍在维护者原生 WSL2 环境中支持并验证。`.dockerignore` 排除了 Git 元数据、已有构建、密钥、原始实验 runs/logs 和 rosbag，同时保留确定性作品集检查所需的已提交基线数据。devcontainer 将当前 checkout 映射到 `/workspace`，默认用于无界面软件开发，不包含 GUI 转发设置。

## CI 范围

工作流使用只读仓库权限。构建环境采用 Jazzy 签名快照，检查 v1.3.0 的规划验收、优化器对照与接口时限、v1.2.0 横穿数据、v1.1.0 公开清单、历史回放摘要、四包软件测试、安装后的六节点合成 ROS 图和工作站只读验证器。Git 身份测试需要完整公开工作区，将不含凭据的公开检出的 Git 元数据只读挂载到容器。测试失败仍保留诊断。独立 Ubuntu 的本地结果与 GitHub Actions 分别报告。

## 仿真验收与规划

复核 v1.1.0 请使用[验收标准](releases/v1.1.0-acceptance.zh-CN.md)、[正式成绩](../artifacts/baselines/v1.1.0/README.zh-CN.md)和[规划消融](../artifacts/baselines/v1.1.0/planning/README.zh-CN.md)。一次演示或合成 ROS 图不能代替正式实验。冻结的 16 项资格与新采集的 160 项正式任务独立计数。

## 安装后 C++ 消费者

Python 测试还会通过当前激活的 `panda_manipulation_cpp` 安装前缀，独立配置、编译并运行一个 CMake 消费者，
检查轨迹库和生成服务的序列化，并核对安装头文件/接口与源码的哈希。
手写 C++ 目标的导出集合只包含 `trajectory_quality`，并传播其公开的 C++17 要求；生成接口仍按 rosidl 标准目标导出。
可执行节点继续安装供 `ros2 run` 使用，不作为链接库导出。
测试通过包发现而非源码目录头文件路径访问接口。这是安装后 API 检查，不构成干净系统或容器复现证明。

原生实验准入核对两类安装。普通安装文件必须与在临时副本上移除 RPATH 后的构建产物一致。
符号链接安装必须解析到同一工作区的预期构建文件，且原始 SHA256 一致，记录为
`resolved_build_symlink_v1`。外部链接和过期的安装哈希仍拒绝；不会修改可执行文件或放宽物理门槛。

## v1.0 历史物理发布门槛

物理 smoke 和发布实验与软件 CI 分开。固定/随机 RGB-D、障碍场景与物理结果要求见[长期路线图](roadmap.zh-CN.md)。合成 ROS 图结果不得计入物理成功率。

先验证发布基础设施，但不形成可靠性结论：

```bash
V1_PROFILE=smoke bash scripts/run_v1_release_validation.sh
```

正式命令会在昂贵的物理矩阵开始前，强制要求已有 commit 且工作树干净：

```bash
bash scripts/run_v1_release_validation.sh
```

它执行固定 10 次、固定种子随机 20 次、三类代表性静态障碍与一次真实 Gazebo wrench 安全停止。`evaluate_v1_release.py` 会拒绝样本缺失、机械臂源码指纹混用、障碍直线路径未阻断或安全停止生命周期不完整，并输出统一 JSON/Markdown 判定。

## 安装态检查器（开发版）

完成构建并加载工作区环境后，无需 Gazebo 或私有采集文件即可验证只读 C++ 检查器：

```bash
ros2 run panda_manipulation_cpp check_loaded_endpoint --help
python3 scripts/check_installed_workcell_verifier.py --output "$(mktemp -d)/verifier"
```

脚本加载已安装的 Panda URDF/SRDF，使用
`panda_manipulation.model_check_session.GenerationSession.from_install` 连续检查三个场景。
中间场景将障碍放入机械臂，预期得到“无碰撞、碰撞、无碰撞”。不发送控制器目标，
不运行抓取；这是安装和场景隔离验证，不是 v1.1 资格任务。

## 参考资料

- [Docker build context 与 .dockerignore](https://docs.docker.com/build/concepts/context/)
- [OSRF Jazzy desktop-full 镜像定义](https://github.com/osrf/docker_images/tree/master/ros/jazzy/ubuntu/noble/desktop-full)
- [GitHub checkout action](https://github.com/actions/checkout)
- [GitHub artifact upload action](https://github.com/actions/upload-artifact)
