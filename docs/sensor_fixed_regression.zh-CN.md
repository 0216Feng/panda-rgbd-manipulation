[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](sensor_fixed_regression.md) [![简体中文](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](sensor_fixed_regression.zh-CN.md)

# 新输入传感器回归 v2

[机器协议](regression_cohorts_v2.json)由 `sensor_regression.py` 生成，原
[v1 协议](regression_cohorts_v1.json)、输入身份和判定不改。v2 绑定快照
b37302d2...、派生世界 9062d121...、项目库及真实自有无调试 SDK maps。原样本数、
成功门槛、种子、顺序、物理/数值预算和无替换规则全部保留。固定每后端十例，
至少九成功且无未解释控制器/身份失败；随机每后端三十例并保留分层；障碍
每家族十例；取消十例且独立停稳。随机/障碍适配仍未具备资格，发布顺序不是
实际执行。

`run_sensor_fixed_regression.py` 默认只生成计划，二十个位置保持 UNRUN，不调度
ROS。执行须通过同源码、无调试的原生和 Python 正常任务，冻结运行/构建身份
及真实传感器/世界读回。不同源码或输入的旧成功不升级。原评分器默认仍严格
验证 v1，只有显式、准确验证的 v2 上下文才能启用新世界/传感器评分。

资格通过后，共享固定循环交替后端顺序，记录所有尝试。不续跑、不替换、不
缩分母、不允许源码/运行文件变化或隐藏控制器失败。缺终态/Stop/清理或身份
不符即停，后续保留 UNRUN。已确认完整性的失败观察可保留后再进入下一例，
不改成成功。报告含全部有限尝试指标、有效 n 及已记录尝试的 Wilson 区间。

```bash
python3 scripts/run_sensor_fixed_regression.py --output-dir artifacts/runs/my_v2_plan
python3 scripts/run_sensor_fixed_regression.py --output-dir artifacts/runs/my_v2_batch \
  --execute --readiness-native artifacts/runs/my_same_source_native \
  --readiness-python artifacts/runs/my_same_source_python
```

先资格、再批次，保持**同一干净提交**，中间不能提交文档。整个过程重查计划/
输入字节及 SDK/传感器/编译/安装执行文件。单固定门槛不等于随机/障碍/取消、
OMPL 贡献、干净复现或正式版；后端策略差异仍禁止框架排名。

2026-10-18 完整实测批次：
源码 475bda5，原生 10/10、Python 10/10，零 UNRUN、零替换，没有控制器失败或
未确认身份/清理。两个同源码资格单独计数，二十二份采集均与独立回读一致；
Python 完整 3514 项通过。当前源码固定门槛通过，不等于最终发布或随机/障碍/
取消门槛。归档包括完整位置、CSV、图表、源码/运行时绑定及小样本置信区间。
