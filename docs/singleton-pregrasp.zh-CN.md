[English](singleton-pregrasp.md) | [简体中文](singleton-pregrasp.zh-CN.md)

# 受保护的静止预抓取对齐

`b21726ec` 的正式槽 `obstacle.positive_y_barrier.07.python` 返回完整笛卡尔响应，却只有一个臂关节点且时长为零。在线避障路径没有接入已有的静止验证器；要求至少两点的重定时服务正确地拒绝了该输入。原失败槽及正式中止结果不变。

候选修复仅在完整保护的在线路径把这种单点送到已有静止验证器。载荷所有权与阶段、九关节新鲜度和静止、关节漂移、实测 FK、关节限位、场景碰撞和净空检查都保持。对齐本身不下发动作，也不影响多点轨迹的重定时。若报告有重叠动作或缺少路径证据，回放仍拒绝。

同布局诊断用 `python3 scripts/diagnostics/run_contact_loss_witness.py --case positive-singleton` 登记，再用同一命令加 `--execute` 执行。若规划仍返回多点，正常抓放不能证明本轮走过修复分支。诊断不计入正式槽位。
