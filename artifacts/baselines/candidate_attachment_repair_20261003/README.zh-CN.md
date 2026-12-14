[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-d73a49.svg)](README.zh-CN.md)

# 执行候选附件修复

2026-10-03，源码 `e82ed8e` 上预声明的一次独立新世界 RGB-D 开发 smoke。
**SUCCESS**，耗时 125.388 秒。独立 Gazebo 验证测得抬升 119.311 mm、
放置误差 5.060 mm、最终倾角 0.0000129 度。流水线完成触觉释放、撤离及
返回 home 执行；没有独立实测 home 收集器，也未证明严格退出。

实时提案不再覆盖执行几何，校准后重新发布载荷变换。碰撞检查及 ACM 不变。
第六段下降比例达到 1.000，实际双指命令目标为 35/24/35 mm，没有重试，
选中候选仍为 `shared_palm_v1_pitch-20_yaw00`。未触发拒绝诊断。这不是每个
成功阶段的附件回读审计，也不证明普遍可靠性。

此前的失败诊断
独立保留。不混算结果、不排名框架、不比较跨框架总耗时。起点、快照、预算、
动态、恢复和验收标准仍有未匹配部分。RGB-D 使用竖直先验，Gazebo 真值参与
载荷校准及独立验收，未测试真实机械臂。

Linux 已复核 179 项 Git 绑定及规范化采集：

```bash
python3 scripts/archive_shared_hand_checks.py --python-capture \
  artifacts/baselines/candidate_attachment_repair_20261003/capture/shared_hand_python_descent_authority_fix_20261003
```

软件检查：1,453 个 Python 用例、91 个 Google Test 用例、九个 CTest 测试组，
共 1,553 项检查，独立用例数 1,544。详见[范围](software_validation.json)及
[未完成正式版门槛](../../../docs/releases/v1.1.0-acceptance.zh-CN.md)。
