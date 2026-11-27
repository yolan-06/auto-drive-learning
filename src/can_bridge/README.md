# 云乐底盘 CAN 驱动

`can_bridge` 支持 NWD、JD01、JD02、JD03、TD。以太网模式使用广成 GCCAN-212 的 UDP 传输，USB 模式使用与 Linux 兼容的 ControlCAN 设备。构建会为目标架构选取仓库内的 ControlCAN 动态库。

```bash
ros2 launch can_bridge can_bridge.launch.xml --show-args
ros2 launch can_bridge can_bridge.launch.xml car_type:=JD03 canbus_type:=1 \
  can_eth_card:=enp1s0 local_ip:=192.168.1.102 can2_remote_ip:=192.168.1.10
ros2 topic echo /vehicle_status
```

以太网模式通过 `can_eth_card` 选择连接网关的网卡，主机 `local_ip` 和网关 IP 应位于同一网段。网关配置见 [以太网转 CAN 配置](doc/以太网转CAN配置.pdf)。

USB 模式使用 `canbus_type:=0`，`main_can_id` 和 `debug_can_id` 选择 CAN1 或 CAN2。云乐底盘通常由 CAN2 控制。在 Linux 中用 `lsusb` 确认设备的 Vendor ID 和 Product ID，并为运行驱动的用户配置访问对应设备的权限。

| 方向 | 话题 | 消息 |
| --- | --- | --- |
| 输入 | `/ecu` | `can_msgs/msg/Ecu`，目标速度 km/h，转角 °，档位和制动状态 |
| 输入 | `/imu_raw` | `sensor_msgs/msg/Imu`，用于以太网模式的姿态帧 |
| 输出 | `/vehicle_status` | `can_msgs/msg/VehicleStatus` |
| 输出 | `/battery_status` | `can_msgs/msg/Battery` |

`ros2 run ecu ecuTest.py` 可启动 ECU 测试工具。协议字段见 [消息定义](../can_msgs/msg)。

原始驱动及底盘协议由云乐提供，原厂手册保存在 [doc](doc)。
