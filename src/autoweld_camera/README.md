# Mech-Eye 采集参数入口

`camera_capture` 是单次 SDK 采集入口，`camera.launch.py`/`camera_node` 提供显式 ROS2 服务。launch 启动时不连接相机、不采集；每次 `/autoweld_camera/capture` 请求由独立进程单次连接、采集、断开。它是阶段性服务包装，**尚非常驻 SDK 连接**。CLI 与服务共用 `/tmp/autoweld_camera_sdk_<uid>.lock`，即使输出根目录不同也互斥；官方 Mech-Mind 节点不参与该锁，使用前须关闭。2026-10-13 两种入口均有成功的真实采集记录；可选纹理 PLY 尚未真机验证。

profile 的 `outputs` 可选择 2D PNG、深度 TIFF、无纹理 PLY、纹理 PLY；参数快照和 manifest 强制保存以追溯。`ros_pointcloud2` 暂为预留项，设为 `true` 会明确拒绝，不会把 SDK 毫米点误发布为 ROS 米单位。`handeye` 当前使用 2D、深度、无纹理 PLY，900 ms 仍是 provisional；`welding_scan`、`debug` 尚未配置 UserSet/采集参数，选择时会报错，不借用 handeye 参数。SDK 工具仅应用 YAML 中非 null/TBD 的运行时参数并读回，**不调用永久保存 API**。数据来自一次 `capture2DAnd3D` 调用，保存调用开始/结束 UTC 时间；这里没有每幅 2D/3D 图各自的精确曝光时刻，不能称为严格同步。

`config/mecheye_profiles.yaml` 是项目唯一人工维护的相机运行参数配置；几何/物理标定只放在 `autoweld_calibration/config/calibration.yaml`。三个 profile 是 `handeye`、`welding_scan`、`debug`。`handeye` 指向指定 Welding 相机、`calib` UserSet、2D `Timed` 900 ms；该曝光仅在 2026-10-07 当时环境验证过 CGB-020 识别，状态为 `provisional`。Welding 投影编码 `Fast/Accurate/Reflective` 及 Reflective 下的 `Faster/MoreComplete` 已作为可选字段接入；默认均为 null，不写设备，具体工件效果须实机比较。`welding_scan` 和 `debug` 当前参数均为 `null`/TBD，**不得视作已配置好的采集 profile**。

当前配置还覆盖 2D 固定曝光、3D 增益/曝光序列、投影亮度、点云平滑及输出类型。可选字段设为 `null` 就保留设备当前值；填值后 SDK 采集入口会写入并立即读回，不匹配则拒绝继续。反光编码模式不允许双次 3D 曝光。`handeye_manual` 同样读取 handeye profile，不另藏一份参数。ROI、深度范围、HDR 2D 序列等尚未进入本项目配置，因为本机 Welding 支持性及与现有参数的相互约束未完成验证；不能将“SDK 头文件有字段”理解为这台设备已可用。

上述已接入字段的名字与范围依据本机 SDK 2.6.0 参数头文件；头文件有参数不代表这台 Welding 相机一定支持，新增的 3D/投影/点云设置尚待真机读回核验。`null` 或 `TBD` 不写入设备；未指定 UserSet 的 profile 拒绝采集。`camera.launch.py profile:=welding_scan` 接口已存在，但当前配置不完整会在启动时失败，不能称为已可用于焊缝扫描。

`ros2 run autoweld_camera camera_profile_apply --profile handeye` 默认仅离线预览，不调用服务。显式 `--apply` 才调用已启动的厂商 ROS2 节点，核对型号/序列号/IP、选择 UserSet、仅写明确指定的参数，并立即读回逐项比较，打印 before/expected/actual。默认只改运行时；只有再显式加 `--save-to-device` 才持久化，且无明确 UserSet 时拒绝持久化。厂商某些读服务不返回错误码，当前驱动用浮点 `-1` 和枚举空串表示失败；工具识别这些哨兵值，但真实机型适配仍需实机验证。任何写入服务的失败或读回不一致都会报错且不会调用持久化服务；此前已成功的运行时写入**不会自动回滚**，现场应重新 dump 检查。

`ros2 run autoweld_camera camera_profile_dump` 只读身份、当前 UserSet 及上述 2D/3D/点云参数，输出 YAML；`--output <新文件>` 用独占创建保存快照。设备不支持的单项读取显示 `null` 和 `unavailable` 原因，不能把该快照直接当成可应用 profile。两个 profile 工具都不采图、不控制机器人；只有 `--apply` 会写相机运行时参数，`--save-to-device` 才会永久保存。相机 SDK 工具与厂商 ROS2 节点可能争用设备，不要同时连接。profile 写入/读回功能仍只有离线 mock 测试，未对真实设备应用。

`camera_validation_once` 是显式单次实验工具，不是正式相机采集节点。`--config <mecheye_profiles.yaml> --inspect` 用本机 SDK 精确核对型号、序列号、IP，只读 UserSet/参数/点云单位；不调用参数设置 API。`--capture --output-dir <新绝对目录>` 才调用一次 `capture2DAnd3D`，从同一帧保存原始 2D PNG、32 位深度 TIFF、SDK XYZ PLY、相机参数与 2D/深度内参。目录必须不存在；PLY、PNG、TIFF 先写临时名，校验后改为正式名。采集要求 SDK 当前点云单位读回为 mm；不会为通过检查而改动设备。只有显式附加 `--runtime-exposure-ms <handeye profile值>` 且当前 UserSet 为 `calib`、模式为 `Timed` 时，才将曝光写入当前运行时参数并立即读回；代码**没有调用设备持久化 API**。此相机工具本身不获取 DOBOT Pose、不提取固定特征；由 `autoweld_calibration` 的验证工具组合这些步骤。

2026-10-13 真实采集时 SDK 输出 `/var/log` 写权限和网卡 IP 探测警告，但两次采集的 manifest 均完成，PLY 文件哈希与记录一致。为减少依赖广播发现和网卡枚举，SDK 工具现按 YAML 中的 IP 直连，再读取设备信息并核对型号、序列号、IP；身份不符时禁止采集。该改动已离线编译和测试，尚未真机复测，不能保证 SDK 内部警告一定消失。SDK 日志路径仍由厂商库控制，本项目不通过提权或修改厂商安装来掩盖警告。

2026-10-08 第一姿态实际读到 `calib / Timed / 30 ms`，与 `handeye` profile 的 provisional 900 ms 不同；30 ms 图像严重欠曝。该次实验数据位于 `~/pointdata/calibration/validation_20261008_142750/`，特征仍未提取，未修改 UserSet 或参数。厂商 ROS2 相机节点在启动时调用 `setPointCloudUnit(Meter)`，所以本次没有用它进行“只读参数检查”；SDK 检查工具不调用该设置函数。

同日经用户授权，以 900 ms 运行时曝光重采的会话位于 `~/pointdata/calibration/validation_20261008_144331_227212/`。参数快照有修改前值、请求值、读回值及 `saved_to_device: false`；完整机器人位姿、图像、深度、PLY 与第一姿态特征结果都在该目录。该次 Tool0 姿态与上述 30 ms 会话不同，不能视为同视角曝光比较。
