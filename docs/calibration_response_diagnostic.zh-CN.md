[English](calibration_response_diagnostic.md) | [简体中文](calibration_response_diagnostic.zh-CN.md)

# 校准响应诊断

`scripts/analyze_calibration_response.py` 只读取保留的 Native 实验记录，不启动
Gazebo、不发布命令、不修改测量或原始判定。输出是输入实验目录之外的新建不可覆盖 JSON。

```bash
python3 scripts/analyze_calibration_response.py \
  --capture artifacts/runs/YOUR_SESSION/tasks/YOUR_CASE/attempt_001 \
  --output artifacts/runs/YOUR_REVIEW/response.json
```

稳定性检查输出共同父坐标系中的最短旋转向量：
`q_sample * inverse(q_reference)`，不是欧拉角相减，也不是物体局部旋转轴。
四元数正负等价，零旋转不虚构方向；非法位姿和不一致坐标系会拒绝处理。

对于现有已完成、刷新次数为零的受控扰动记录，工具重判固定命令生命周期，绑定
实际校准参考，并按接收时刻拆分施力前、命令持续中、清除后三段，保留样本、
旋转/平移峰值、沿命令力矩轴的带符号投影和采样空窗。缺失阶段保持未知
（`null`），不记为零。清除后的旋转不会算作施力期间峰值。输出附输入哈希。
初版不支持发生刷新的事务，不能将两个参考窗口静默合并。

Pose 桥接消息没有采集时间戳，接收对齐和 50 ms 保留间隔无法证明 50 ms 脉冲内
的连续运动。发布力矩不等于测得的传递力矩，摩擦/PID 配置不等于接触力测量。
本工具不授予物理刷新成功、因果关系、资格、实机安全或正式版本验收结论。
现有自然/受控诊断矩阵和原始结果均不改变。

独立声明的新采集可启用[被动接触观测](calibration_contact_observer.zh-CN.md)，保留
原始接触/双侧力矩、位姿和关节接收记录，不改变旧轨迹记录策略。
