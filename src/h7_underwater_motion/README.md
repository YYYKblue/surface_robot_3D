# 水下单动作协议

`h7_underwater_motion` 提供水下前进、转向、停车、心跳和状态解析。V4 串口桥通过 `/under/follow/command` 接收单条指令，并在 `/under/follow/status` 发布匹配的确认与结果。[协议字段和状态机](FOLLOW_PROTOCOL.md)

节点由 `h7_rs485_bridge` 在启用水下设备时启动。串口配置和机型选择见设备桥说明。[H7 设备桥](../h7_rs485_bridge/README.md)
