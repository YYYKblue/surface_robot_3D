# MID360 水面定位

本包在已有地图上运行 FAST-LIO 与 BBS3D 重定位。原始输入为 `/livox/lidar`（`interfaces/msg/CustomMsg`）和 `/livox/imu`，支持通过 `/initialpose` 设置初始位姿。地图目录应包含有效的 `globalmap.pcd` 与 `trajectory.pcd`。建图、定位和任务应选择同一个地图根目录和地图名。

```bash
source install/setup.bash
ros2 launch fastlio_localization run_mid360_indoor.py map_path:="$PWD/map" map_name:=pool_01 start_rviz:=false
```

独立入口在 `/global_map` 发布已加载的三维点云，定位成功后通过 `/lidar_localization` 和 `/imu_localization` 发布里程计。船体到雷达的安装外参来自 [lidar_mounting.yaml](config/lidar_mounting.yaml)。

当前水面船使用雷达与 IMU，已移除上游的 `/gps/fix` 重定位分支。`h7_robot_bringup` 提供地图栅格和可选定位边界，本包的就绪检查节点据此发布 `/map` 与 `/pool_cleaning/localization_ready`。就绪参数见 [localization.yaml](config/localization.yaml)，估计器参数见 [ros2_mid360_indoor.yaml](config/ros2_mid360_indoor.yaml)。

首次配置时自动检测 CUDA，有工具链时构建 GPU 后端，其余主机构建 CPU 后端。要显式选择 CPU，可以执行 `colcon build --packages-up-to fastlio_localization --cmake-args -DBUILD_CUDA=OFF`。CPU 与 CUDA 构建均保留地图体素缓存工具。 [上游 FAST-LIO Localization](https://github.com/WillCode1/fastlio_localization)
