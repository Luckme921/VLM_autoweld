# Eye-In-Hand 人工引导标定与离线验证

2026-10-20 判定原则修正：本机官方 Mech-Eye SDK 示例先以 `testRecognition` 预览，再用 `addPoseAndDetect` 的 `ErrorStatus::isOK()` 决定是否增加姿态计数。项目 OpenCV 圆点/留白检查曾分别造成假阴性和超出 SDK 判定范围，现只保存为**诊断信息**，不阻止 SDK 采样。`v` 的状态只按 SDK `testRecognition` 报告；Enter 在机器人静止检查后再次调用 SDK 识别，再调用 `addPoseAndDetect`。SDK 拒绝时记录失败尝试、不增加计数，并允许调整姿态重试；SDK 成功且图片、机器人状态可靠才计数。官方 README 仍建议操作者检查标定板完整可见及曝光；SDK 返回成功不代替人工判断。预检图与 SDK add 图是不同曝光帧。`sample_XXX` 是**尝试编号**。

会话 `handeye_20261020_190341_212248_67a7bcc5` 第 4 组：保存的 raw 与 SDK 图均显示 20 个圆点中心在画面内，SDK 返回成功；板实体下缘不在图内。保存证据不能证明 SDK 错误接受了“缺圆点”的图，也不能排除操作者现场看到的是另一帧。该组若不符合操作者要求，SDK 内部无法撤销，保留数据并新开会话，不得通过改文件伪装为未采样。

`handeye_manual` 是人工引导入口。普通 Enter 采样不运动机器人。复现时先按 `h` 查看历史 session 和 pose，按 `s` 选定**上一次完整标定的 session_id**；它在本次运行中锁定且写入当前 `session.json`。按 `r` 只能复现该历史 session 中 SDK 成功录入的姿态，不能混用其他批次。复现检查历史 SDK 成功状态与识别图，再用当前关节状态经 MoveIt 规划，在**已有的 RViz** 显示轨迹，不另启动窗口；只有操作者逐次输入 `EXECUTE <pose_id>` 才向 `/execute_trajectory` 发送请求。复现速度/加速度比例默认 0.02，由独立 MoveIt 请求指定，**不继承 RViz 滑块**。它不请求控制权、不使能。到位后**不会自动录入旧样本**，仍需在当前标定板位置按 `v` 看视野、再按 Enter 采新图；失败可跳过，用新姿态补足。此回放路径只完成离线检查，尚未真机验证，不能把历史姿态当作现在安全、可见或碰撞无风险的保证。标定板在单次 session 中必须保持固定。

离线检查：`ros2 run autoweld_calibration handeye_manual --dry-run`；只读查看历史姿态参考：`ros2 run autoweld_calibration handeye_manual --list-poses`。未来获当次许可并关闭其他相机连接程序后，运行 `ros2 run autoweld_calibration handeye_manual`。它自动创建 `~/pointdata/calibration/handeye_<timestamp>_<随机号>/`，不接受旧目录续跑。`v` 只拍 2D 并调用 `testRecognition`，把原始图、SDK识别图与检查结果存入 `previews/`，**不调用 addPoseAndDetect、不增加有效样本**。SDK识别成功不等于已人工确认20个圆点完整入镜及物理编号；操作者必须查看图片。Enter 才预检并尝试录入，失败可调整姿态重试；`l` 查看本次样本、`h` 查看历史姿态参考、`k` 查看覆盖提示、`c` 加 `YES` 显式求解、`q` 退出。历史参考位于 `~/pointdata/calibration/pose_library/`，只保存关节角、Tool0、参考识别图等数据；它**不自动回放**，且旧板位置下的可见性和安全性不保证。

每次采样有两个关节/法兰位姿检查，并在 SDK 调用期间通过本机 DOBOT 驱动约 10 Hz 的 `/joint_states` 连续监测。读数丢失或检测到运动时失败；有限采样频率仍不能证明绝对零运动。`testRecognition` 失败发生在 SDK 录入前，可重试；若 `addPoseAndDetect` 已调用后状态错误、图像缺失或运动，则保存诊断并终止本次会话，**不能从文件撤销或恢复 SDK 内部样本**。成功样本保存独立 `sample.json`、原始 2D（与 SDK add 为不同调用）、预检和 SDK 识别图、原始/矩阵 Tool0、实际关节角、前后状态及相机参数。有效样本至少 15，默认建议 20；`k` 仅提示近重复和旋转轴覆盖，不以单一阈值自动宣称质量合格。结果只写 `candidate.yaml`，保留方向/精度未验证状态，不修改 `calibration.yaml` 的 `hand_eye.result`。独立验证仍使用既有20圆点3D工具及至少5个未参与求解姿态。

## 已核对的接口

- DOBOT ROS2 `GetPose` 服务为 `/dobot_bringup_ros2/srv/GetPose`，请求显式填 `user: 0, tool: 0` 且要求 `res == 0`。此前同姿态 Tool0/Tool2 与 GetAngle 刚体关系交叉验证支持 `GetPose` 的 fixed-axis XYZ Euler，`R=Rz*Ry*Rx`；此结论只用于 GetPose，不可机械套到实时反馈 `ToolVectorActual`。`calibration.yaml` 记录了已验证约定，live 工具直接转换为 SDK 的 mm + `qW,qX,qY,qZ`，不用 Tool2、焊枪 TCP 或 URDF Link6 FK 替代 Tool0。
- 本机 Mech-Eye SDK 2.6.0 `HandEyeCalibration`：`initializeCalibration(camera, EyeInHand, boardModel)`；`addPoseAndDetect(camera, Transformation(x_mm,y_mm,z_mm,qW,qX,qY,qZ), image)`；成功后至少 15 个不同姿态；`calculateExtrinsics(camera, output)` 输出平移单位米。sample 支持 `rzyx/rzyz/rxyz/rzxz/sxyz`，但 SDK 本体输入是四元数，无需把 DOBOT 欧拉角字符串直接交给 SDK。
- 2.6.0 header 和 sample 把输出变量叫 `cameraToBase`，却没有给 Eye-In-Hand 输出的明确 `T_A_B` 定义。通用官方说明只能确认这是相机与法兰之间的外参，不能证明此 API 返回方向。故本项目暂存原始七数，`sdk_output_direction: TBD`；通过独立验证判别直接/逆变换，不按变量名猜测。

本机参考：`/opt/mech-mind/mech-eye-sdk/include/area_scan_3d_camera/HandEyeCalibration.h`、`samples/cpp/area_scan_3d_camera/Calibration/HandEyeCalibration/`、`~/dobot_ws/src/DOBOT_6Axis_ROS2_V4/dobot_msgs_v4/srv/GetPose.srv`。

底层 `handeye_sdk_capture` 仍要求新会话目录、YAML 路径和已验证姿态约定；`handeye_manual` 为它生成这些参数。它核对相机型号/序列号/IP，按同一 handeye profile 选择 UserSet、仅运行时应用并读回 2D 曝光及显式填写的可选 3D/投影/点云参数，**不调用设备永久保存 API**。`null` 参数不写设备。相机 SDK 锁与 AutoWeld 相机采集共用，但官方 Mech-Mind ROS2 节点不参加此锁，必须先关闭。SDK 2.6.0 头文件没有撤销单样本或从磁盘恢复内部求解状态的 API；`addPoseAndDetect` 开始后若只读查询、读回或图片保存抛错，本次会话标记为 tainted 并禁止求解，重启必须新建 session。此 live 路径尚未实机验证。

2026-10-07 样本中，`[-94.6331, 1.0131, -177.1989]` 经官方 option 5 的计算恰好得到记录的 `[0.023067,-0.011975,0.735009,-0.677559]`。这**只证明 sample 执行了固定轴 XYZ 欧拉转换**，不证明 DOBOT `GetPose` 本来就使用该约定。下一轮不运动的核查：机器人停稳后紧接着取得 Tool0 与 Tool2 的 `GetPose`，使用 `handeye_cli audit-convention --tool0 ... --tool2 ... --config <calibration.yaml>` 比较两种解释与已标定 Tool0→Tool2 的平移/旋转残差；最好在多个不同的既有静止姿态复核，并记录完整响应。当前机器人服务未运行，未执行此核查。

## 历史姿态约定审计步骤（已完成，不是下一次标定的前置操作）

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

可操作的替代实验：另取至少三组不参与求解的静止姿态，在每组保存原始 2D 图、3D depth/PLY、`GetPose(user=0,tool=0)` 和时间戳；选 CGB-020 同一个**物理圆心**，在 2D 检测后使用 SDK 2.6.0 `getPointCloudAfterMapping(depthMap, textureValidMask, intrinsics, pointCloud)` 将 2D mask 映射到 3D（本机 header 为 `Mapping2DToDepth.h`，要求点云单位 mm）。`validation_feature_extract --session <validation目录>` 已实现 5×4 非对称圆点检测与单个圆心 7×7 像素邻域的 SDK 映射；不要把 PNG 像素下标当成 unorganized PLY 点下标。若圆心映射不稳定，可比较固定板平面的法向和面上特征，但**不能把不同姿态各自任取一个平面点当成同一物理点**。将每组相同特征的点交给 `verify`，分别按 candidate 与 inverse(candidate) 计算逐姿态 `P_base`、均值、RMS 和最大偏差。

2026-10-08 第一姿态实验目录 `~/pointdata/calibration/validation_20261008_144331_227212/`：`validation_capture_once` 在 `calib` UserSet 将 2D 曝光由 30 ms **仅运行时**改为 900 ms，读回 900 ms，未调用设备持久化；采集前后 Tool0 位姿差 0.0001 mm。2D 图完整显示 CGB-020 5×4 圆点阵列。SDK 映射得到当前图像左上角圆心 `P_camera = [-131.5451, -20.6792, 372.9425] mm`；49 个映射点局部中位离散度 0.457 mm，回投影误差 0.510 px，与原始 PLY 最近点相距 0.182 mm。当前 `feature_2d3d.yaml` 仅标记为**单姿态候选固定特征**：跨姿态必须核验板标签/网格方向，确保抽取的是同一个物理圆点。当前正式 `hand_eye.result` 仍为 null，尚不能判别 candidate 方向或精度。30 ms 的较早数据在另一个 Tool0 姿态，不可作同视角曝光 A/B 对照。

`record --phase calibration|validation --detection success|failure --pose X,Y,Z,Rx,Ry,Rz --evidence <实际证据> [--point-camera-mm X,Y,Z]` 只记录外部结果。`record-live-pose` 参数类似，但从 DOBOT 只读服务自动获取六数，避免人工抄写；**SDK 检测成功/失败及图片仍需独立提供**，且务必确保机器人在读 Pose 与相机检测之间保持静止。会话包含样本序号、UTC 时间、原始控制器 Pose、约定状态、在已确认约定下的四元数/转换矩阵、相机序列号、UserSet/profile、检测状态、图片路径及可选 3D 点。未确认约定时不生成四元数/矩阵。验证样本必须未参与 SDK 标定，且至少三组、机器人平移跨度至少 10 mm。样本的检测成功是人工提供的事实，本工具无法独立认证图片内容。

SDK 成功计算后，用 `candidate --session ... --output ... --sdk-result x,y,z,qW,qX,qY,qZ` 保存**原样输出**，要求至少 15 个成功的 calibration 样本。建议先录入所有 calibration 与 held-out validation 样本，再建 candidate；后续修改会话会使候选失效。`verify --session ... --candidate ... --output ...` 分别测试原样为 `T_flange_camera` 与原样为 `T_camera_flange`：

`P_base(i) = T_base_Tool0(i) · T_flange_camera · P_camera(i)`

报告列出逐姿态 Base 点坐标、均值、最大偏差、RMS 偏差。必须确认每次是同一个固定物理角点；小 RMS 本身不能排除系统误差。若两种方向都接近、两者都差，或机器人姿态变化不足，则继续采样/排错，不更新正式标定。

最后人工审查报告及现场几何关系后，`promote` 必须指定 `--direction flange_camera|camera_flange --confirm ACCEPT_HAND_EYE --config <源码 calibration.yaml>`。约定未确认的会话无法运行 `verify`，因此也无法晋升。默认门限为 RMS ≤ 5 mm、最大误差 ≤ 10 mm，选中方向的 RMS 必须小于另一方向的一半；门限可按实验精度要求收紧。已有 hand_eye 结果默认拒绝覆盖；重新标定需另加 `--replace-existing --confirm ACCEPT_REPLACE_HAND_EYE`。更新前会在原配置旁保留带 UTC 时间戳的备份，只替换 `hand_eye` 段，不改 `welding_tcp` / `payload`。本流程的质量报告为独立固定点一致性指标，不是 SDK 自带 residual。

## 尚未真机验证

- 人工引导入口的 UserSet/曝光应用、2D 图保存、SDK 识别时序、10 Hz 关节监测与异常处理仍只有离线构建/测试；下一次必须先做少量安全静止姿态的现场试运行，确认读数和图像质量，再决定是否采集完整 15～30 组。SDK 内部状态不支持从文件恢复，中断须新建 session。旧官方 sample 的 15 组 Pose/图像完整配对不能事后补造。
- `calculateExtrinsics` 的 Eye-In-Hand 输出方向及候选精度仍需独立验证。至少 5 个未参与求解的姿态，使用固定板20个同编号圆点比较 candidate 和 inverse(candidate) 的 Base 一致性；不得仅凭 SDK success 更新正式外参。历史 X_original/X_diagnostic 仅供实验对照。
