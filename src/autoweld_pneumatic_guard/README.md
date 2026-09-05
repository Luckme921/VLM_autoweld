# autoweld_pneumatic_guard

该包提供气动相机保护壳的独立 ROS2 C++ 串口控制节点。

## 当前设备

- USB 串口芯片：CH340，USB ID `1a86:7523`
- 稳定设备路径：`/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`
- 内核驱动：`ch341`
- 串口参数：9600 baud、8 数据位、无校验、1 停止位、无流控

如果更换 USB 转换器，必须重新执行 `ls -l /dev/serial/by-id/` 并更新 YAML，不能继续假定路径相同。

## ROS2 接口

- 节点：`pneumatic_guard_node`
- 服务：`/pneumatic_guard_node/set_open`
- 类型：`std_srvs/srv/SetBool`
- `data: true`：打开保护壳
- `data: false`：关闭保护壳

协议：

| 操作 | 发送 | 成功回复 |
| --- | --- | --- |
| 打开 | `A0 01 03 A4` | `A0 01 01 A2` |
| 关闭 | `A0 01 02 A3` | `A0 01 00 A1` |

节点启动时不会发送串口命令。只有在 `dry_run=false` 时调用服务，节点才会打开串口、发送命令并检查回复。

## 首次终端准备

每个新终端都要执行：

```bash
source /opt/ros/humble/setup.bash
cd ~/autoweld_ws
source install/setup.bash
```

没有执行 `source install/setup.bash` 时出现 `Package 'autoweld_pneumatic_guard' not found` 属于正常现象。

修改源码或 YAML 后先重新构建：

```bash
cd ~/autoweld_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select autoweld_pneumatic_guard
source install/setup.bash
```

## dry-run 测试（不操作硬件）

配置文件默认保持 `dry_run: true`。启动节点：

```bash
ros2 run autoweld_pneumatic_guard pneumatic_guard_node --ros-args \
  --params-file ~/autoweld_ws/install/autoweld_pneumatic_guard/share/autoweld_pneumatic_guard/config/pneumatic_guard.yaml
```

另开一个已完成环境准备的终端，调用：

```bash
ros2 service call /pneumatic_guard_node/set_open std_srvs/srv/SetBool "{data: true}"
ros2 service call /pneumatic_guard_node/set_open std_srvs/srv/SetBool "{data: false}"
```

dry-run 日志必须包含：

```text
DRY-RUN MODE: service calls only print frames; the serial port will not be opened
dry-run: would open, request=A0 01 03 A4
dry-run: would close, request=A0 01 02 A3
```

看到 `dry-run: would ...` 只代表模拟成功，不代表继电器收到回复，也不会听到继电器动作声。

## 真实硬件模式

真实测试前必须确认：

```bash
id
ls -l /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
```

`id` 输出应包含 `dialout`。执行 `sudo usermod -aG dialout luck` 后必须注销并重新登录，现有终端不会自动获得新用户组。

只有获得当前明确的真实硬件操作许可并确认现场安全后，才可启动真实模式：

```bash
ros2 run autoweld_pneumatic_guard pneumatic_guard_node --ros-args \
  --params-file ~/autoweld_ws/install/autoweld_pneumatic_guard/share/autoweld_pneumatic_guard/config/pneumatic_guard.yaml \
  -p dry_run:=false
```

启动真实模式本身不发送命令；之后调用 `set_open` 服务才会驱动气动保护壳。

真实成功回复示例：

```text
guard open command acknowledged: A0 01 01 A2
guard close command acknowledged: A0 01 00 A1
```

如果出现 `serial response timeout`、`unexpected response` 或权限错误，不得把该次动作判定为成功。

按 `Ctrl+C` 停止节点。节点停止时不会自动发送打开或关闭命令。

## 测试

```bash
cd ~/autoweld_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --packages-select autoweld_pneumatic_guard
colcon test-result --verbose
```

## 硬件验证记录

2026-09-05 已完成首次真实硬件验证：

- 打开命令收到回复 `A0 01 01 A2`；
- 关闭命令收到回复 `A0 01 00 A1`；
- 继电器和气动保护机构均产生了对应动作。

当前验证仅覆盖本节点的单次打开和关闭功能，尚未与相机节点或自动任务流程组合测试。
