# AutoWeld

AutoWeld 是基于 ROS2 Humble 的自动焊接项目，目标硬件包括 DOBOT CR5A、CC262 控制柜、Mech-Mind 三维相机、MIG/MAG 焊枪和气动相机保护机构。

第一阶段采用“拍照生成 PLY，再离线提取焊缝和规划轨迹”的方案，不进行实时视觉跟踪。开发遵循逐节点实现、逐节点测试的原则，暂不提供总 launch。

## 当前进度

- 已实现 `autoweld_pneumatic_guard`：通过 CH340 串口控制相机气动保护壳。
- 已完成保护壳打开、关闭及串口回复的真实硬件验证。
- 已确认 DOBOT 和 Mech-Mind 官方 ROS2 工作空间的基本启动与状态/采集接口。
- 已有 `autoweld_camera` 单次 SDK 采集、profile 工具及显式请求的 ROS2 服务入口；2D、深度、PLY 与参数快照按独立目录保存。新服务入口尚未真机验证。
- 已有 `autoweld_bringup` 的 monitor/moveit 组合启动及显式控制 CLI；launch 不自动获取控制权或使能。900 ms 仅为 CGB-020 当前环境的临时可识别曝光。
- 已建立 `autoweld_calibration` 的统一标定数据源及离线 MoveIt `welding_tcp` overlay。Tool 2 是相对控制器 Tool0（物理法兰）的六点 TCP；当前 CR5 URDF 的 `Link6` 仅作名义法兰，控制器与模型 FK 的姿态相关误差另行研究。

相贯管工件可用 `autoweld_operator` 工作台取景、重新拍照、提取焊缝并分段规划。已保存的 ROI 点云也可用虚拟摆放检查曲线、偏置和 CR5 运动学。几何标定未验收时，工作台保留相机系结果，仅开放模拟摆放。操作命令在 `order.txt` 第 5 节。

## 构建

```bash
source /opt/ros/humble/setup.bash
cd ~/autoweld_ws
colcon build --packages-up-to autoweld_operator autoweld_pneumatic_guard
source install/setup.bash
```

常用启动和测试命令见 [`order.txt`](order.txt)。

## 工作空间

- `~/autoweld_ws`：本项目源码。
- `~/dobot_ws`：DOBOT 官方 ROS2 工作空间，本项目不修改其源码。
- `~/colcon_ws`：Mech-Mind 官方 ROS2 工作空间，本项目不修改其源码。

厂商接口参考：

- [DOBOT 6Axis ROS2 V4](https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V4/blob/main/README_ZH.md)
- [Mech-Eye ROS 2 接口](https://docs.mech-mind.net/zh/eye-3d-camera/latest/api/ros2.html)

## 标定数据

唯一人工维护的几何标定文件是 [`src/autoweld_calibration/config/calibration.yaml`](src/autoweld_calibration/config/calibration.yaml)，相机运行参数单独维护在 [`src/autoweld_camera/config/mecheye_profiles.yaml`](src/autoweld_camera/config/mecheye_profiles.yaml)。`install/` 内的副本由构建生成。Tool 2 使用已交叉验证的固定轴 XYZ 欧拉角；实时 `ToolVectorActual` 文档及厂商 MoveIt 插件的旋转向量表示属于不同接口，不应混用。Tool0 为物理法兰；`Link6` 是当前 URDF 的名义法兰。离线 overlay 从 YAML 派生固定关节，不修改厂商工作空间。2026-10-07 的原始外参与后续诊断拟合外参都仅为候选，正式 `hand_eye.result` 保持空值，不得用于真实焊接。详见[手眼工具与待核实项](src/autoweld_calibration/HAND_EYE.md)。

## 数据约定

第一阶段焊缝算法以完整落盘的 PLY 文件为主要输入。正式相机节点应为每次任务生成唯一 `task_id`，先写同一文件系统中的 `.tmp` 文件，完整关闭并校验后再原子重命名为最终 `.ply`。算法只能接收最终 PLY 的绝对路径。

## 安全

未经现场确认，不执行机器人使能、运动、MoveIt Execute、继电器动作、气动动作或焊机起弧。真实设备测试与离线测试必须明确区分。
