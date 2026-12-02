# 普通黑色水下船控制桥

通过 V4 中位握手接收方向和速度，报告左右行走、顶升和前滚刷机型的控制状态。状态字段为 `model_id=1`、`motor_profile=original_bldc`。黑色与蓝色的电机混控均由各自下位机执行。 [桥代码](bridge.py)

[under_bridge](under_bridge) 提供普通黑色和蓝色水下机共用的会话、网络网关和状态处理，基础启动的水下 WebSocket 由 `under_ui_port` 配置；单独运行水下服务时，从 [config.json](config.json) 读取监听地址与端口。默认入口会按机型自动接入。要指定本船，在已加载工作区运行：

```bash
ros2 launch h7_rs485_bridge bridge.launch.py under_model:=black
```

水下 ROS 话题、网络端口、会话令牌和构建步骤见[总包说明](../../../README.md)。
