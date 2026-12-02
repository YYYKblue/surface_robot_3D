# 水面船控制桥

Nano 通过 V4 RS485 下发水面方向、速度、电推组、第五电推和滚刷指令，发布 IMU、控制权及板端命令确认。水面、两机联控和水下单机使用同一串口进程。串口收发、CRC 和轮询时隙检查由这里的 [RS485 公共库](rs485/README.md) 提供。水面会话及总线调度见 [bridge.py](h7_rs485_bridge/bridge.py)，水下机型选择见 [selection.py](h7_rs485_bridge/selection.py)。

[follow.py](h7_rs485_bridge/follow.py) 将水下单条前进、转向和停车动作接到该串口，根据实际发送的命令和匹配的 V4 ACK 推进状态机。启用水下设备后可订阅 `/under/follow/status` 查看会话、IMU 和执行结果。

水面操作员使用工作空间网关的 WebSocket 8765。ROS 接口位于 `/pool_cleaning/hardware/`，包括 `control_state`、`acquire_control`、`actuator_command`、`release_control` 和 `safe_stop`。启用水面 ROS 任务租约时加 `output_enabled:=true`。只接水面船可运行：

```bash
ros2 launch h7_rs485_bridge bridge.launch.py start_under:=false
```

`serial_port` 可覆盖现场 USB by-path。`ui_enabled:=false` 关闭桥的 ROS 操作员通道。WebSocket 监听由 `robot_bringup.launch.py` 的 `start_ui` 参数控制。联控与固件验证入口见[总包说明](../../README.md)。
