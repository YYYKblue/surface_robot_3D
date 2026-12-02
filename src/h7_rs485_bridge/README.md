# H7 水面船与水下船

Nano 通过 USB 转 RS485 与 H7 下位机交换指令和状态，串口为 115200 8N1。水面船、普通黑色和蓝色水下机共用 Nano 端的 ROS 2 包 `h7_rs485_bridge`。水面控制桥内的 [RS485 公共库](surface/H7_boat_nano_bradge/rs485/README.md) 同时供 V4 控制桥和已有的 V3 节点使用。每条船的下位机目录使用工程名，配对的 Nano 控制桥目录在同一工程名后加 `_nano_bradge`。操作界面将指令交给 Nano，控制桥经 RS485 下发指令，并向界面回传板端状态。

| 船型 | 下位机 | 控制桥 | 总线地址 / model |
|---|---|---|---|
| 水面船 | [五路电推和双滚刷](../../firmware/surface/H7_boat/README.md) | [Nano 水面控制、共享串口](surface/H7_boat_nano_bradge/README.md) | 1 / 0 |
| 普通黑色水下船 | [左右行走、顶升和前滚刷](../../firmware/underwater/black/H7_under/README.md) | [普通黑色控制桥](underwater/black/H7_under_nano_bradge/README.md) | 2 / 1 |
| 蓝色水下船 | [三路电调和联动顶升](../../firmware/underwater/blue/H7_under_blue/README.md) | [蓝色控制桥](underwater/blue/H7_under_blue_nano_bradge/README.md) | 2 / 2 |

## 构建与启动

在已构建基础包的 Nano 工作区根目录执行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-up-to h7_robot_bringup h7_underwater_motion h7_rs485_bridge
source install/setup.bash
ros2 launch h7_rs485_bridge bridge.launch.py
```

桥自动识别当前接入的水下机，也可用 `under_model:=black` 或 `under_model:=blue` 指定机型。仅使用水面船时加 `start_under:=false`。随原 Nano 基础设备启动时，执行 `bash src/h7_robot_bringup/scripts/start_robot.sh`。一条共享总线接一台水下机，由 Nano 的一个进程持有串口、应答地址 3。换机前停车，完成新机的中位握手后使用新的会话令牌。

普通黑色和蓝色水下机共用 `/under/status`、`/under/command`（std_msgs/String，JSON）和 `/under/stop`（Trigger），桌面端从 Nano 网关的 WebSocket 8766 操作水下机，水面端口为 8765。收到 `h7_control.ready=true` 后，使用当前 `session` 发送命令，例如 `{"target":"h7","control_session":"当前令牌","direction":"forward","speed_percent":20}`，持续行走按 10 Hz 续发。

启用水下桥后，`/under/follow/command` 和 `/under/follow/status` 提供 V1 单动作执行和板端确认。协议及独立水下机用法见 [跟随协议](../h7_underwater_motion/FOLLOW_PROTOCOL.md)。

Keil 工程入口为各船下位机目录中的 `MDK-ARM/*.uvprojx`，HEX 在同工程的 `MDK-ARM/Objects/`。水面第五电推沿用本次交付的 V4 方向，+100% 对应 1900 μs；旧现场 V3 固件对应 1100 μs。实机切换时须确认安装方向。

离线联调在已加载工作区执行 `colcon test --packages-select h7_rs485_bridge`，验证两款水下机的协议、握手、主备切换、命令确认及单动作接口。

## 总线对接

帧头 A5 5A，版本 42，后接类型、源/目的地址、payload 长度、发送端 boot、轮询序号和毫秒时钟，最后为 CRC16-CCITT（初值 FFFF，从版本字节算起）。多字节字段小端。水面发 01 轮询水下（02 回答），发 03 轮询 Nano（04 回答）；水下单机发 05（06 回答），水面用 07 取回主站。一个授权对应一次应答。物理时隙为水下 50 ms、主机 80 ms，主机应答须在轮询起点后 75 ms 内到板。

04 的 payload 包含 4 字节主站 boot 和水面、水下命令各 20 字节。06 包含 4 字节主站 boot 和 20 字节水下命令。两种应答末尾均按 V4 协议填充 24 个零字节。两个设备各自按 boot、epoch、新序号和中位握手验收。03 携带水面与水下各 40 字节的状态报告。02 的 payload 为 4 字节主站 boot 和 40 字节水下报告，05 的 payload 为 40 字节水下报告。板端电脑命令超时 400 ms，遥控样本超时 300 ms。遥控分别抢占两台设备。

[总线定义](../../firmware/surface/H7_boat/Communication/Inc/bus_protocol.h) · [轮询和主备切换](../../firmware/surface/H7_boat/Communication/Src/bus_app.c)
