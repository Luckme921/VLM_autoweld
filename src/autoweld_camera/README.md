# Mech-Eye 采集参数入口

`config/mecheye_profiles.yaml` 是项目唯一人工维护的相机运行参数配置；几何/物理标定只放在 `autoweld_calibration/config/calibration.yaml`。三个 profile 是 `handeye`、`welding_scan`、`debug`。`handeye` 指向指定 Welding 相机、`calib` UserSet、2D `Timed` 900 ms；该曝光仅在 2026-10-07 当时环境验证过 CGB-020 识别，状态为 `provisional`。`welding_scan` 和 `debug` 当前参数均为 `null`/TBD，**不得视作已配置好的采集 profile**。

目前只管理项目关心的 2D 曝光模式/时间、3D gain、点云表面平滑；名字与范围依据本机 SDK 2.6.0 参数头文件。头文件有参数不代表 Welding 机型一定支持，3D/点云字段尚待真机只读核验。`null` 或 `TBD` 不写入设备；若未指定 UserSet，也不能写任何参数。未来 PLY capture node 应接受 `profile:=welding_scan`，但在采集前必须核验 profile 非空、设备身份/UserSet/参数读回符合预期；当前尚无该 capture node，不能宣称已实现联动。

`ros2 run autoweld_camera camera_profile_apply --profile handeye` 默认仅离线预览，不调用服务。显式 `--apply` 才调用已启动的厂商 ROS2 节点，核对型号/序列号/IP、选择 UserSet、仅写明确指定的参数，并立即读回逐项比较，打印 before/expected/actual。默认只改运行时；只有再显式加 `--save-to-device` 才持久化，且无明确 UserSet 时拒绝持久化。厂商某些读服务不返回错误码，当前驱动用浮点 `-1` 和枚举空串表示失败；工具识别这些哨兵值，但真实机型适配仍需实机验证。任何写入服务的失败或读回不一致都会报错且不会调用持久化服务；此前已成功的运行时写入**不会自动回滚**，现场应重新 dump 检查。

`ros2 run autoweld_camera camera_profile_dump` 只读身份、当前 UserSet 及上述 2D/3D/点云参数，输出 YAML；`--output <新文件>` 用独占创建保存快照。设备不支持的单项读取显示 `null` 和 `unavailable` 原因，不能把该快照直接当成可应用 profile。两个工具都不采图、不控制机器人；只有 `--apply` 会写相机运行时参数，`--save-to-device` 才会永久保存。相机 SDK hand-eye sample 与厂商 ROS2 节点可能争用设备，不要同时连接。本轮仅离线 mock 测试，没有连接设备。
