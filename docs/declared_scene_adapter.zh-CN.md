[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](declared_scene_adapter.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](declared_scene_adapter.zh-CN.md)

# 预声明变化世界采集适配器

源码 3abcb31 新开发资格
完成三个 Y 分层采集和六次物理任务，与六次无动作观察分开。旧失败/未运行
保留，不宣称 errno 61 修复或正式随机门槛。冻结 v1/v2 清单及就绪标志不变，
下一步是扩大源码绑定语料/运行器。

首轮源码绑定开发
通过负 Y 双端任务，但中心 Y 采集异常后停止，五个位置保留 UNRUN。三次带观察
包装的无动作诊断未复现，不能替换资格。完整 Python 3563 项通过，扩大适配器
资格仍未完成。

`declared_regression_scene_v1` 从未修改的[冻结顺序](regression_cohorts_v2.json)生成
三十个随机或三十个障碍场景单元。单元 ID 不含后端后缀，例如
`random.negative_y.01`，两端共享相同设置。不接受任意目标/世界覆盖、新种子、
修改样本数或更容易的替换场景。

视觉源采集和两个任务采集器均接受 `--regression-scene`，省略时保留原始默认
世界字节。选中单元须使用钉住的基础世界，显式指定 `--sensor-implementation
serialized --sensor-binding absolute_sdf`。只改变目标 XY，以及障碍单元预声明的
障碍位姿/盒尺寸；相机、机器人安装、惯性、接触参数、其他 XML 和注释不变。
随后共享传感器绑定器只改变 Sensors 插件文件名。元数据分别保留原始基础、
场景世界与最终派生世界身份。

场景坐标用于创建世界，不是规划目标捷径。每个变化世界须先独立采集无动作
RGB-D 快照。任务采集器要求同源码提交、相同派生世界字节及既有共享几何/
初始场景准入。两端启动相同生成世界，并从该世界构建规划场景。规划目标继续
使用冻结视觉中心和原有实时守卫，采用已披露直立先验，不是真值或视觉六维姿态。

```bash
python3 scripts/capture_controlled_rgbd_snapshot.py \
  --output-dir artifacts/runs/my_changed_source \
  --regression-scene random.negative_y.01 \
  --sensor-implementation serialized --sensor-binding absolute_sdf
```

通过 `regression_scene.command()` 生成完整策略任务命令，不逐项省略执行守卫。
保留累计计算 40 s、外层 240 s、夹爪/接触/时序/恢复/数值策略、物理阈值、实测
回零、有限命令距离及严格 Stop/清理。

`declared_scene_development_capture_v1` 是显式独立回读上下文，不是正式批次门槛。
它用钉住的基础世界和冻结实际传感器身份重建场景，验证视觉源和任务精确采用，
保留全部既有物理、控制器及读回检查。混用固定/变化上下文、另一场景、修改
元数据/字节/运行时、旧源码或缺失实时输入证明均失败关闭。默认 v1 和显式 v2
固定读者仍拒绝变化输入。

实现和离线测试不等于随机/障碍适配器已合格。须先在预声明分层进行同源码、
无动作采集及双端完整物理任务，并保留所有资格失败。通过后才可另开预注册
批次，执行全部原定位置、不替换；开发采集不计入正式分母。
固定批次仍绑定之前
的独立源码。更广场景和最终发布门槛保持 OPEN。
