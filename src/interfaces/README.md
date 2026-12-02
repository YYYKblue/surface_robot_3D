# 工作空间自定义 ROS 2 接口

所有项目自定义 `.msg`、`.srv` 均由 `interfaces` 生成。点云、清洗和硬件控制话题沿用各自的名称。

| 原类型所在包 | 迁移到 interfaces 的类型 |
| --- | --- |
| `livox_ros_driver2` | `CustomPoint`、`CustomMsg` |
| `h7_pool_cleaning` | `ActuatorCommand`、`ControlState`、`AcquireControl`、`ReleaseControl` |
| `slam_interfaces` | `InsPvax`、`VehiclePose`、`SlamMode` |

在同一工作空间构建所有发布者、订阅者、服务端及客户端，然后重新加载环境。独立部署的 ROS 消费者也须使用新类型，如 `from interfaces.msg import CustomMsg`。旧 rosbag 记录着旧类型名，直接回放时无法匹配新订阅者；需先转换类型标识并验证后再用于回放。现有 PCD、PGM、YAML 地图可以继续使用。

```bash
source install/setup.bash
ros2 interface package interfaces
ros2 interface show interfaces/msg/CustomMsg
ros2 interface show interfaces/srv/AcquireControl
```
