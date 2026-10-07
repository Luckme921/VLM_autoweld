# Eye-In-Hand 离线手眼工具

`handeye_cli` 默认仅处理外部数据。只有显式 `record-live-pose` 子命令会调用 DOBOT **只读** `GetPose(user=0,tool=0)`。另有 `handeye_sdk_capture` C++ CLI，可在姿态约定独立确认、操作者明确输入确认标记后连接 SDK 相机和只读 DOBOT 服务；每按一次 Enter 才采一组，不使能或移动机器人。本轮仅编译、运行离线自测，没有运行 live 采样。目标结果是控制器物理 Tool0（法兰）到相机的 `T_flange_camera`，与焊枪 TCP 完全独立。

## 已核对的接口

- DOBOT ROS2 `GetPose` 服务为 `/dobot_bringup_ros2/srv/GetPose`，请求必须显式填 `user: 0, tool: 0`；`res == 0` 后才使用 `robot_return`。此前三姿态 Tool0→Tool2 只读交叉验证支持固定轴 XYZ 欧拉角，但原始完整序列未归档；DOBOT 实时反馈 `ToolVectorActual` 文档写旋转向量，MoveIt 插件也默认旋转向量。它们不是 `GetPose` 定义的直接证明。**手眼链路的 GetPose 姿态约定当前重新标记 TBD**，工具默认只保存原始六数、不生成四元数或矩阵；下一轮应以同姿态控制器 `GetPose` 和实时 `ActualQuaternion` 独立对照。不能以当前 Tool2 或 URDF `Link6` FK 替代控制器 Tool0。实际采样应确认机器人停稳，并保存查询时刻。
- 本机 Mech-Eye SDK 2.6.0 `HandEyeCalibration`：`initializeCalibration(camera, EyeInHand, boardModel)`；`addPoseAndDetect(camera, Transformation(x_mm,y_mm,z_mm,qW,qX,qY,qZ), image)`；成功后至少 15 个不同姿态；`calculateExtrinsics(camera, output)` 输出平移单位米。sample 支持 `rzyx/rzyz/rxyz/rzxz/sxyz`，但 SDK 本体输入是四元数，无需把 DOBOT 欧拉角字符串直接交给 SDK。
- 2.6.0 header 和 sample 把输出变量叫 `cameraToBase`，却没有给 Eye-In-Hand 输出的明确 `T_A_B` 定义。通用官方说明只能确认这是相机与法兰之间的外参，不能证明此 API 返回方向。故本项目暂存原始七数，`sdk_output_direction: TBD`；通过独立验证判别直接/逆变换，不按变量名猜测。

本机参考：`/opt/mech-mind/mech-eye-sdk/include/area_scan_3d_camera/HandEyeCalibration.h`、`samples/cpp/area_scan_3d_camera/Calibration/HandEyeCalibration/`、`~/dobot_ws/src/DOBOT_6Axis_ROS2_V4/dobot_msgs_v4/srv/GetPose.srv`。

`handeye_sdk_capture` 要求新会话目录、profile YAML、统一 `calibration.yaml` 中的 `hand_eye.robot_pose_convention_status: verified_for_handeye` 及一致约定、以及 `CONVENTION_INDEPENDENTLY_VERIFIED` 确认标记；缺任一项不会连接。当前正式配置为 `TBD`，所以 live 采样被硬性阻止。它核对相机序列号、IP、UserSet 和运行时曝光，只读核对而**不自动改相机参数**。采样时先读 Tool0 Pose，直接转为 SDK 的 `qW,qX,qY,qZ`，调用 `addPoseAndDetect`，保存图像及 `session.json`；再读一次 Pose，若期间位姿变化超过阈值立即停止且不计算结果。成功不少于 15 组时才能按 `c` 求解，并只生成 `candidate_raw.json`，不写正式 `calibration.yaml`。SDK 内部状态不能从文件恢复，因此禁止用已有目录续跑。该程序的 C++ 数学和编译已离线检查，但相机/机器人交互尚未实机验证。

2026-10-07 样本中，`[-94.6331, 1.0131, -177.1989]` 经官方 option 5 的计算恰好得到记录的 `[0.023067,-0.011975,0.735009,-0.677559]`。这**只证明 sample 执行了固定轴 XYZ 欧拉转换**，不证明 DOBOT `GetPose` 本来就使用该约定。下一轮不运动的核查：机器人停稳后紧接着取得 Tool0 与 Tool2 的 `GetPose`，使用 `handeye_cli audit-convention --tool0 ... --tool2 ... --config <calibration.yaml>` 比较两种解释与已标定 Tool0→Tool2 的平移/旋转残差；最好在多个不同的既有静止姿态复核，并记录完整响应。当前机器人服务未运行，未执行此核查。

## 下一次接入硬件：先做静止、只读的姿态约定审计

不要先重采 15 组。现场先确认机器人完全静止、工具和 User 坐标系未改动，启动已核准的 DOBOT 只读状态服务；**不得**执行 RequestControl、EnableRobot、ClearError、SetPayload 或任何运动命令。保持同一姿态，依次保存以下三条命令的完整响应、时间戳与 `res`；若服务要求使能/控制权，立即停止：

```bash
ros2 service call /dobot_bringup_ros2/srv/GetPose dobot_msgs_v4/srv/GetPose "{user: 0, tool: 0}"
ros2 service call /dobot_bringup_ros2/srv/GetPose dobot_msgs_v4/srv/GetPose "{user: 0, tool: 2}"
ros2 service call /dobot_bringup_ros2/srv/GetAngle dobot_msgs_v4/srv/GetAngle "{}"
```

必要时以同一组 GetAngle 关节角调用只做正解计算的 `PositiveKin`（`user: '0', tool: '0'` / `tool: '2'`），但不要发运动命令。将 Tool0、Tool2 的六数原样输入离线工具：

```bash
ros2 run autoweld_calibration handeye_cli audit-convention \
  --tool0 'X,Y,Z,Rx,Ry,Rz' --tool2 'X,Y,Z,Rx,Ry,Rz' \
  --config ~/autoweld_ws/src/autoweld_calibration/config/calibration.yaml
```

工具分别按 fixed-axis XYZ Euler 和 rotation vector 构造 `T_base_Tool0`、`T_base_Tool2`，用已验证的 `T_Tool0_Tool2` 计算两种解释的平移和旋转残差。只根据同姿态实测残差决定约定；如二者不能清楚区分，继续保留 `convention_unverified`。若确认为 XYZ Euler，今天通过官方 option 5 得到的 raw candidate 仅可进入后续独立验证，**仍不是正式外参**；若确认为 rotation vector，立即标记旧 candidate `invalid_for_final_use`，之后才用自己的 SDK 工具重新采集。第二优先级是另取至少三组未参与求解的姿态，用同一个固定 3D 特征检验 candidate 和 inverse(candidate) 的 Base 系位置一致性，判别外参方向。当前 archive 必须维持 `candidate_only / convention_unverified / direction_unverified`，正式 `hand_eye.result` 保持 null。

## 离线记录流程

建议会话文件置于 `~/pointdata/calibration/handeye_<timestamp>/`。先 `create --session ... --id ... --board CGB_20`，板型应按实物铭牌选择。默认 `--pose-convention unverified`；只有独立证据确认后，才可显式选择 `fixed_xyz_euler_deg` 或 `rotation_vector_deg`，并提供 `--convention-evidence`。今天 CGB-020 的实验文件已归档到 `~/pointdata/calibration/handeye_20261007_212231/`，但 15 组完整 Pose 与图片的对应关系缺失。每组先从控制器**只读**取得 `GetPose(user=0,tool=0)`，再由现场操作者明确触发 SDK `addPoseAndDetect`，记录真实成功/失败与图片或日志证据。

当日 SDK raw 七数 `[-0.136430, 0.156534, 0.181811, 0.654067, -0.696199, 0.144044, -0.258369]`（XYZ 米、四元数 WXYZ）只存为 `candidate_only`；姿态约定 `convention_unverified`，输出方向 `direction_unverified`。这些数字**不能**写进正式 `hand_eye.result`。

本机 Mech-Eye Welding、固件 V2.5.4 对 `extractCurrentImageFirstCorner` 的 F 命令真实回复 `-11: Unsupported command`。原因未从可见源码确认，验证流程**不能依赖 F**；应从 3D 标定板点、2D 圆心结合深度，或固定板平面得到相机系观测。机器人静止、板固定时取同一个物理特征，不能把不同帧、不同点强行配对。

可操作的替代实验：另取至少三组不参与求解的静止姿态，在每组保存原始 2D 图、3D depth/PLY、`GetPose(user=0,tool=0)` 和时间戳；选 CGB-020 同一圆心索引，在 2D 检测后使用 SDK 2.6.0 `getPointCloudAfterMapping(depthMap, textureValidMask, intrinsics, pointCloud)` 将 2D mask 映射到 3D（本机 header 为 `Mapping2DToDepth.h`，要求点云单位 mm），再对该圆心附近有效点做局部平面拟合取得 `P_camera`。若圆心映射不稳定，可比较固定板平面的法向和面上特征，但**不能把不同姿态各自任取一个平面点当成同一物理点**。将每组相同特征的点交给 `verify`，分别按 candidate 与 inverse(candidate) 计算逐姿态 `P_base`、均值、RMS 和最大偏差。该 2D/3D 对应提取尚未写成自动代码，也尚未真机验证。

`record --phase calibration|validation --detection success|failure --pose X,Y,Z,Rx,Ry,Rz --evidence <实际证据> [--point-camera-mm X,Y,Z]` 只记录外部结果。`record-live-pose` 参数类似，但从 DOBOT 只读服务自动获取六数，避免人工抄写；**SDK 检测成功/失败及图片仍需独立提供**，且务必确保机器人在读 Pose 与相机检测之间保持静止。会话包含样本序号、UTC 时间、原始控制器 Pose、约定状态、在已确认约定下的四元数/转换矩阵、相机序列号、UserSet/profile、检测状态、图片路径及可选 3D 点。未确认约定时不生成四元数/矩阵。验证样本必须未参与 SDK 标定，且至少三组、机器人平移跨度至少 10 mm。样本的检测成功是人工提供的事实，本工具无法独立认证图片内容。

SDK 成功计算后，用 `candidate --session ... --output ... --sdk-result x,y,z,qW,qX,qY,qZ` 保存**原样输出**，要求至少 15 个成功的 calibration 样本。建议先录入所有 calibration 与 held-out validation 样本，再建 candidate；后续修改会话会使候选失效。`verify --session ... --candidate ... --output ...` 分别测试原样为 `T_flange_camera` 与原样为 `T_camera_flange`：

`P_base(i) = T_base_Tool0(i) · T_flange_camera · P_camera(i)`

报告列出逐姿态 Base 点坐标、均值、最大偏差、RMS 偏差。必须确认每次是同一个固定物理角点；小 RMS 本身不能排除系统误差。若两种方向都接近、两者都差，或机器人姿态变化不足，则继续采样/排错，不更新正式标定。

最后人工审查报告及现场几何关系后，`promote` 必须指定 `--direction flange_camera|camera_flange --confirm ACCEPT_HAND_EYE --config <源码 calibration.yaml>`。约定未确认的会话无法运行 `verify`，因此也无法晋升。默认门限为 RMS ≤ 5 mm、最大误差 ≤ 10 mm，选中方向的 RMS 必须小于另一方向的一半；门限可按实验精度要求收紧。已有 hand_eye 结果默认拒绝覆盖；重新标定需另加 `--replace-existing --confirm ACCEPT_REPLACE_HAND_EYE`。更新前会在原配置旁保留带 UTC 时间戳的备份，只替换 `hand_eye` 段，不改 `welding_tcp` / `payload`。本流程的质量报告为独立固定点一致性指标，不是 SDK 自带 residual。

## 尚未实现 / 待真机验证

- ROS2 `GetPose` 已可只读自动记录原始六数；C++ SDK live session 驱动已编译，**未实机运行**，需先确认姿态约定，再现场验证时序、相机 UserSet 读回、图像格式与异常恢复。SDK 内部采样重启恢复未实现，发生中断应启动新 session。今天的旧官方 sample 结果无法用本工具事后补全 15 组 Pose/图像映射。
- 首次实机应核验时间同步、Tool0 语义、固定角点识别是否稳定、SDK 输出方向和误差门限；不得仅凭 SDK success 推广正式外参。
