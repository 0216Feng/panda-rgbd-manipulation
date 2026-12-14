[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](random_regression_runner.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](random_regression_runner.zh-CN.md)

# 冻结随机语料与任务运行器

位姿配置资格失败：
源码 23aa4d5 保留三个通过的源、一个通过的原生任务、一个 Python 节点失败和
四个 UNRUN，正式批次未启动。修复 9d2df11 仅通过软件验证，须新输入及完整新
资格验证，不能恢复旧位置。

10 月 20 日批次，10 月 24 日审计：
源码 1819e62 的三源/六任务资格通过独立回读。正式批次在采集阶段停止，保留
25 个已记录源、一个 RUNNING 和四个 UNRUN；六十任务均为 UNRUN，语料未冻结。
旧会话/进程已不存在，25 个已记录源的判定全部回读一致。保留此未完成批次，
下一次须新建完整批次。

精度修复候选验证通过完整
软件、三十精确输入、180 相邻值拒绝及失败设置的新物理诊断。原批次不恢复，
仍须新同源码资格与新完整批次。

首轮源码绑定运行：
源码 1370128 通过资格及三十正式源，七个任务成功、一个原生运动前失败后停止，
五十二个 UNRUN。离线复现定位到默认 JSON 解析一 ULP 误拒，须新候选修复，
不追溯重评旧结果。

[随机专用机器协议](random_regression_v1.json)保留父 v1/v2 的随机种子、场景顺序、
全部物理/数值限制与阈值：每端三十任务，至少 27/30，且每个 Y 分层至少 9/10。
任何未解释控制器失败或未确认完整性都不能通过完整批次。旧固定协议 ID、输入、
就绪标志和历史判定不变。继承的固定 ID 只是参考，不是随机输入；本运行器以
新生成的逐场景语料为准。

没有任意试验数覆盖或恢复执行选项。默认 `cohort` 为三十个视觉源、六十个
成对全新世界任务；默认动作仅生成计划，全部位置写 UNRUN，不分发 ROS。

```bash
python3 scripts/run_random_regression.py --output-dir artifacts/runs/random_plan
```

## 同源码资格

执行前，在同一干净提交和冻结运行时上验证首个声明负/中/正 Y 单元。独立资格
模式为三次新视觉采集、六个完整任务，不授予正式随机门槛。旧源码、诊断输入
或单独绿色汇总都不够；运行器重放全部源/任务文件和原始判定。

```bash
python3 scripts/run_random_regression.py --mode qualification --execute \
  --output-dir artifacts/runs/random_qualification
python3 scripts/run_random_regression.py --execute \
  --qualification-dir artifacts/runs/random_qualification \
  --output-dir artifacts/runs/random_cohort
```

两条命令间保持**同一干净提交**，资格/语料/任务执行中不提交文档或改变运行时。
必须使用新输出，旧位置不能覆盖或续跑。持续检查源码、安装执行文件、SDK/项目
传感器、编译配置、依赖版本和计划字节。运行时参考世界哈希只标记基础环境，
每个实际场景分别绑定自己的派生世界身份。

## 完整位姿校准配置

独立 `full_pose_settled_v3` 配置在两端加入可选的
[夹持载荷稳定性准入](payload_settling.zh-CN.md)。其[独立协议](random_regression_settled_v3.json)
保留原物理限制及样本数，v1/v2 协议字节不变。它必须重新完成同源码资格验证，
不能用 v2 结果授权。

默认仍为 `translation_v1`，历史机器协议保持不变。显式选择
`--execution-profile full_pose_v2` 才会启用原生和 Python 的完整位姿校准。
其独立[机器协议](random_regression_pose_v2.json)绑定两个策略及共享双连杆实测
FK 要求，不改变场景顺序、样本分母、物理阈值、计算额度或期限。计划、语料
协议 ID、任务命令、请求/实际策略回读和资格验证重放均绑定该配置。平移配置
的资格不能授权位姿配置的正式批次，反向也不可以。历史判定不变。

```bash
python3 scripts/run_random_regression.py --mode qualification --execute \
  --execution-profile full_pose_v2 \
  --output-dir artifacts/runs/pose_qualification
python3 scripts/run_random_regression.py --execute \
  --execution-profile full_pose_v2 \
  --qualification-dir artifacts/runs/pose_qualification \
  --output-dir artifacts/runs/pose_random_cohort
```

两步均使用新的干净源码和新目录。第二条命令在分发前重新核对全部六个资格
任务，不能用此前分开的 Python/原生单次开发结果替代。完整位姿测量仍使用
仿真辅助旋转变化和初始视觉直立先验，不是未知初始姿态的视觉 6D 估计。
既有规划/恢复差异仍存在，不能据此给框架排名。

## 采集、冻结、执行

每个 CLI 批次有新 UUID 写入计划。采集器验证 `--acquisition-plan-file`，将计划
ID、批次 ID、用途模式、源码和场景同时写入配置、结果和参与哈希的快照正文，
读者核查三份。资格/正式输入及其他批次输入不能直接搬目录混用。旧默认采集
省略可选绑定、行为不变，但不能充当此运行器资格。

正式任务前先按原顺序采齐三十个视觉源。各源使用正常无动作 RGB-D 采集器、
声明设置和显式 serialized/absolute 传感器绑定。十个原始观察、源码、精确世界、
快照、自有无调试 SDK maps、异常策略、无任务活动及严格 Stop/清理均须通过。
源失败保留原错误/异常栈并停止后续源，六十个任务保持 UNRUN，不删除或替换
失败世界。

所有源通过才生成 `corpus.json`，内容身份绑定计划、源码/运行时、场景顺序、
视觉快照 ID、上下文和每源八个证据文件哈希。双端共享同场景快照，正式语料
不复用资格输入。每个任务前后核查语料字节及全部冻结源文件/上下文；缺失或
变化即停，不回退真值位姿。

既有完整采集器保留夹爪/接触/几何、准入、时序/恢复/数值策略、累计计算 40 s、
任务外层 240 s、有限命令世界距离及独立抬升/放置/倾角/回零。源采集仍为 120 s。
完整性确认的规划或物理失败照录，可进入下个声明任务；未解释控制器失败即使
生产者报 SUCCESS 也仍失败，完整性缺失停止后续。不新增重试或放宽容差。

## 报告边界

`journal.json`、`summary.json`、`attempts.csv`、`report.md` 保留全部声明位置。
汇总含每端/分层、成功/失败/未运行、已记录尝试的 Wilson 区间，及含失败尝试
的全部有限指标和有效 n。资格只使用 `DEVELOPMENT_PASS`，不冒充正式 `PASS`；
源采集不计为物理任务。

单源/任务上下文只校验单次采集，不授予批次门槛；正式随机汇总另行应用原要求。
原生仍走现有控制器适配器，不是 MTC `Task.execute()`；搜索、IK、阶段、事务和
恢复差异禁止框架排名。输入保留直立先验、既有真值辅助载荷/恢复/标定/评分，
不代表纯视觉或真机验证；SDK maps 与命令间隙保留既有有限范围。

实现/离线测试不等于批次通过。同源码资格、全部三十源和六十任务仍须实际证据。
障碍/取消、OMPL 贡献/消融、干净复现、最终发布验收分别保持 OPEN，也不凭后续
成功推断旧 errno 61 根因/修复。
