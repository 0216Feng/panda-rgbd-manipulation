[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](native_controller_cancellation.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](native_controller_cancellation.zh-CN.md)

# 原生控制器取消

原生/Python 手臂停止开发矩阵
新增原始原生手臂取消和显式自有执行能力下的独立有限停稳，保留初始来源契约
审计失败。这只完成一个开发探针，不授予正式故障/可靠性或完整等价。

## 契约

原生 MTC 控制器适配器在已接受目标结果超时时保留原始失败原因，只请求一次取消，在任务线程观察应答和终态。执行器回调不得阻塞。这属于控制器通信证据，不代表物理停稳或正式验收完成。

观察采用 `steady_clock` 墙钟，不使用仿真时间。应答预算五秒；终态预算为应答之后五秒，或从原有五秒应答截止点开始计算。允许终态先到达，但迟到应答不能重置总预算。

- CancelGoal 返回码为 0，`goals_canceling` 恰好包含一个与已接受目标相同的 16 字节 UUID。
- 终态为 CANCELED（状态码 5），封装结果 UUID 也必须对应同一目标。
- 应答与终态载荷非空，观测耗时有限、非负且在原始预算内，没有通信异常或截止时间错误。
- 任务维持 FAILED 和原始超时原因，不允许后续任务运动或重试。清理未确认时阻止新目标。

`controller_cancellations` 保存 UUID、返回码、终态及错误码、耗时、验证错误、action 名称、阶段及原始原因。`physical_stop_verified` 固定为 false。夹爪记录复用 `shared_hand_cancel_v1`，机械臂记录采用 `owned_controller_cancel_v1`。正常动作成功条件与物理任务验收保持不变。

## 验证协议

纯测试拒绝错误、空或多个 UUID、拒绝取消、非取消终态、缺失或非有限及迟到耗时、空载荷和通信异常。真实 ROS action 通信测试覆盖：另一个目标仍活动时仅取消所拥有目标、取消被拒绝、应答后返回 ABORTED、只有应答而无终态。这些测试使用本地测试 action server，不是 Gazebo 或实机控制器。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select panda_manipulation_cpp \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
colcon test --packages-select panda_manipulation_cpp --event-handlers console_direct+
colcon test-result --verbose
```

Release 构建后，使用已提交源码和独立新世界运行原生物理回归，保留日志、构建指纹、独立物理测量与退出结果。不重写历史实验；验证前不宣称结果。

## 可选的实际运动取消探针

探针默认关闭，沿用共享的首次夹爪命令、实际静止起点和全机器人碰撞扫描。
只有在两秒墙钟预算内测得双指都移动至少 0.5 mm 才触发取消；没有测到运动时
不会改用固定延时。原生任务及独立物理验证器必须都保持 `FAILED`。

独立只读 ROS 采集器观察终态后一秒（最多两秒）的新鲜、时间戳递增的关节数据。
至少三个样本跨度达到 0.2 秒，沿用机械臂/夹爪速度上限 0.02 rad/s、0.002 m/s，
以及位移上限 0.001 rad、0.0001 m。原始反馈绑定原目标 UUID 与实际命令起点；
采集器不发运动命令、不验证回原位。禁止重试、附着物体、机械臂运动或改判成功。
只有原因匹配且所属目标取消已验证的预期探针，原生进程才正常退出（退出码 0）；
发布的任务状态和物理验证仍保持 `FAILED`。触发/取消未验证或其他失败仍非零退出。

```bash
python3 scripts/run_mtc_gazebo_smoke.py --native-services --require-clean-shutdown \
  --grasp-candidate-policy shared_palm_v1 --gripper-command-policy shared_hand_goals_v1 \
  --gripper-execution-policy shared_hand_execution_v1 --probe-hand-cancellation \
  --output-dir artifacts/runs/native_hand_cancel_motion
```

采集前提交源码并对两个包进行 Release 构建，归档原始日志、停稳样本、模型/构建/
源码绑定和正常退出证据。冻结重放直接核查原生记录，不构造 Python 任务命令。
正常物理回归独立保存。探针通过不等于抓取成功或正式故障批次通过。
运行器复制 build 程序，用源码绑定的 CMake 脚本移除副本 RPATH，再要求完整归一化
SHA256 与安装程序相同，并保留原始 build 和安装哈希；不排除代码或数据段。
若安装采用复制目标，只运行 `cmake --build` 不足以更新实际 ROS 可执行程序。

## 剩余验收门槛

开发检查点保留夹具与路径失败、通过的软件复跑，以及独立的原生正常物理回归。它不是新的候选版。

独立的实测运动检查点
验证一次原生夹爪取消及独立停稳，保留原始退出失败，并独立运行正常物理回归。
这不代表正式故障批次或正式版完成。

迟到接受目标目前只保证尽力取消请求最多一次，没有证明应答、终态或物理停止；接受超时始终设置 `controller_stop_unconfirmed=true` 并失败。完整迟到接受、拒绝取消及机械臂取消故障批次、接触所有权和传感器/场景快照对齐，以及[正式验收](releases/v1.1.0-acceptance.zh-CN.md)仍未完成。软件通信测试不能计入物理试验或视为完整 Python/MTC 对齐。
