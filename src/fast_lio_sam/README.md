# MID360 水面建图

本包在 ROS 2 Humble 下接收 `/livox/lidar`（`interfaces/msg/CustomMsg`）与 `/livox/imu`，以 FAST-LIO 估计里程计，使用 GTSAM 优化关键帧和回环。节点发布 `/odom_fix`、`/cloud_registered`、`/lidar_keyframe_trajectory`。构建依赖包含 PCL、Eigen 和 GTSAM。

雷达驱动已运行、工作空间已构建时，在工作空间根目录执行。地图名需为新目录名，也可省略并使用时间戳。

```bash
source install/setup.bash
ros2 launch fast_lio_sam run_mid360.py map_path:="$PWD/map" map_name:=pool_01 start_rviz:=false
```

正常结束建图（前台 Ctrl+C，或操作端保存）后，检查选中目录的 `globalmap.pcd`、`trajectory.pcd`、`map.pgm`、`map.yaml`。采集阶段须有有效扫描和运动产生的关键帧。建图配置见 [ros2_mid360.yaml](config/ros2_mid360.yaml)。[上游 FAST-LIO-SAM](https://github.com/WillCode1/fast_lio_sam)
