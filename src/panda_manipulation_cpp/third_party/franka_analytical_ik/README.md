# Panda analytical inverse kinematics

The unmodified `franka_ik_He.hpp` by Yanhao He is from
[franka_analytical_ik, revision ab45e21](https://github.com/ffall007/franka_analytical_ik/tree/ab45e21e02aef71a3055d96ade7f96f00f7ec2dc).
It is distributed with its upstream [Apache-2.0 license](LICENSE). We use
the four-branch `franka_IK_EE` function and system Eigen, not the bundled Eigen.

此目录保留上游原始头文件及许可证，仅使用固定腕角的四分支逆运动学函数。
这些解是候选关节构型，不代表已通过工位碰撞、夹持或轨迹检查。
