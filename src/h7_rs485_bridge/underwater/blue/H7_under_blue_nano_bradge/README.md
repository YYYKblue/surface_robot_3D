# 蓝色水下船控制桥

使用蓝色三路电调的状态配置，两个顶升共用一路输出。状态字段为 `model_id=2`、`motor_profile=blue_esc`。桥下发方向与百分比，前后行驶的 IMU 纠偏由蓝色下位机执行。 [桥代码](bridge.py)

默认入口会按机型自动接入。要指定本船，在已加载工作区运行：

```bash
ros2 launch h7_rs485_bridge bridge.launch.py under_model:=blue
```

水下 ROS 话题、网络端口、会话令牌和构建步骤见[总包说明](../../../README.md)。
