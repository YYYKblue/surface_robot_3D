# H7 基础设备与操作网关

ROS 包 `h7_robot_bringup` 提供设备启动、地图管理、定位就绪检查和遥控网关。弓字形覆盖由 `h7_surface_coverage` 执行。

## 雷达、建图和定位入口

| 功能 | 包与入口 |
| --- | --- |
| MID360s 点云和 IMU | [livox_ros_driver2](../livox_ros_driver2/README.md) |
| 建图、回环、保存 PCD 和栅格 | [fast_lio_sam](../fast_lio_sam/README.md) |
| 加载已有地图、重定位、里程计和就绪检查 | [fastlio_localization](../fastlio_localization/README.md) |
| 项目自定义消息与服务 | [interfaces](../interfaces/README.md) |

`robot_bringup.launch.py` 已经启动雷达时，建图和定位共用同一份点云。基础设备包为定位就绪检查提供作业边界和栅格。

## 在 Nano 上启动

基础设备由 `surface189-paired.service` 自启时，直接复用该服务。手动启动基础设备时，在 Nano 工作区执行：

```
source /opt/ros/humble/setup.bash
cd /home/nvidia/Desktop/Ros2_ws
source install/setup.bash
ros2 launch h7_robot_bringup robot_bringup.launch.py \
  bridge_config:="$PWD/src/h7_robot_bringup/config/h7_bridge.yaml" \
  brush_supported:=true \
  start_under:=true \
  under_config:="$PWD/src/h7_rs485_bridge/underwater/black/H7_under_nano_bradge/config.json"
```

基础包从 h7_rs485_bridge 安装共用的串口和水下网关 Python 模块。水面、水下共用一条 RS485 总线，由 `pool_h7_bridge` 打开串口。启用水下桥后，`/under/status` 提供独立 IMU 航向，`/under/command` 与 `/under/stop` 用于手动控制和停车。同步源码时保留现场串口路径、设备地址和标定参数。[共享总线与更新步骤](../h7_rs485_bridge/surface/H7_boat_nano_bradge/README.md)

选图后，网关可预览弓字形规划并发布到桌面地图。点击开始后，控制器使用所选地图的 FAST-LIO 位姿，通过水面桥申请控制权。[弓字形覆盖](../h7_surface_coverage/README.md)

基础启动通过 `start_ui:=true` 运行包内的 `pool_ui_gateway`。订阅 `/operator/board_state`，通过 `/operator/manual_input` 转交有时限、带会话标识的手动输入。水面 WebSocket 默认 8765，启用水下桥时再监听 8766，可通过 `ui_bind`、`ui_port`、`under_ui_port` 修改。水面遥控 CH12 稳定换档时，桥在 `/pool_cleaning/hardware/ch12_mapping_edge` 发布一次 `std_msgs/msg/UInt64`，值为 Nano 单调时钟下的 RC 样本时间（纳秒）。本机网关按实际建图进程执行启动或保存，超过 300 ms 的事件丢弃。Windows UI 可以离线，水下板也可关闭。使用终端独立启动的 FAST-LIO 仍在原终端按 Ctrl+C 保存。

使用已保存地图时，在另一个已加载工作区环境的终端启动定位，将地图名替换为实际目录名：

```
ros2 launch fastlio_localization run_mid360_indoor.py map_name:=实际地图目录名
```

需要检查定位就绪状态时，使用同一地图目录启动 `pool_localization.launch.py`。该入口默认读取已有里程计，投影 MID360 数据为 `/pool_cleaning/scan`，发布 `/map`、`/pool_cleaning/map_pose` 和 `/pool_cleaning/localization_ready`。已有设备启动时可指定 `publish_sensor_alias:=false`，由设备节点提供该变换。

优先读取 `map.yaml` 和 `map.pgm`。仅有 FAST-LIO 点云地图时，按建图轨迹附近的高度切片生成定位栅格。提供与地图同名匹配的 `pool_geometry.yaml` 可指定边界。省略显式边界时，定位就绪检查使用地图原点、方向和尺寸，以及实时扫描与占据栅格的重合度。

189 桌面端可在预览后选择双机巡游。网关将 `h7_bow` 的 `start_paired` 操作转给 `/bow_coverage/start_paired`，并通过原有 `cancel` 同时撤销水面控制和本次水下动作。[双机巡游](../h7_surface_coverage/README.md#双机巡游)

### 189 USB 摄像头

189 的独立服务 `surface189-usb-camera.service` 使用 GStreamer 读取 Realtek USB Camera 的 V4L2 by-id 采集节点。客户端连接 `rtsp://192.168.1.189:8554/usb` 时开始采集，多客户端共享一路 H.264，640×480、15 fps，编码目标 900 kbit/s。查看服务日志可用 `journalctl -u surface189-usb-camera.service`。

在 189 工作空间根目录部署：

```bash
sudo apt-get install gir1.2-gst-rtsp-server-1.0 gstreamer1.0-plugins-ugly
sudo install -Dm644 src/h7_robot_bringup/scripts/usb_camera_rtsp.py /usr/local/libexec/surface189/usb_camera_rtsp.py
sudo install -m644 src/h7_robot_bringup/scripts/surface189-usb-camera.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now surface189-usb-camera.service
```
