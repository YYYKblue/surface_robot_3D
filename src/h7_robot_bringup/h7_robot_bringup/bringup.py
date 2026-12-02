"""Shared launch assembly: one selected map, one mounting transform, one H7 owner."""
from pathlib import Path
import sys
import yaml
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from livox_ros_driver2.bringup import lidar_node
from fastlio_localization.bringup import localization_node, mounting_file, mounting_node
from .map_config import DEFAULT_MAP_NAME, default_map_root, read_geometry


def bridge_node(value, sim, under=None):
    return Node(package="h7_rs485_bridge", executable="fleet_bridge", name="pool_h7_bridge",
        output="screen", parameters=[value("bridge_config"), sim, {
            "serial_enabled": value("serial_enabled") == "true",
            "output_enabled": value("output_enabled") == "true",
            "brush_supported": value("brush_supported") == "true", **(under or {})}])


def sensor_alias_node(lidar, sensor, sim):
    if not lidar or not sensor or lidar == sensor:
        raise ValueError("sensor alias requires distinct, nonempty frames")
    return Node(package="tf2_ros", executable="static_transform_publisher",
        name="pool_lidar_sensor_alias", parameters=[sim],
        arguments=["--frame-id", lidar, "--child-frame-id", sensor])


def robot_launch_description():
    """Map-independent devices, kept running across mapping and navigation."""
    share = Path(get_package_share_directory("h7_robot_bringup"))
    defaults = dict(bridge_config=str(share/"config/h7_bridge.yaml"),
                    mounting_config=str(mounting_file()), lidar_config="",
                    cloud_topic="/livox/lidar", imu_topic="/livox/imu",
                    start_lidar="true", serial_enabled="true", output_enabled="true",
                    brush_supported="true", publish_sensor_alias="true", use_sim_time="false",
                    start_under="false", under_config="", start_ui="true",
                    ui_workspace=str(default_map_root().parent), ui_map_root="",
                    ui_bind="0.0.0.0", ui_port="8765", under_ui_port="8766")
    arguments = [DeclareLaunchArgument(k, default_value=v,
                 **({"choices": ["true", "false"]} if v in ("true", "false") else {}))
                 for k, v in defaults.items()]
    return LaunchDescription([*arguments, OpaqueFunction(function=robot_nodes)])


def ui_gateway_process(value):
    """The PC connects to this managed process; opening UI never starts motion."""
    workspace = Path(value('ui_workspace')).expanduser().resolve()
    root = Path(value('ui_map_root')).expanduser().resolve() if value('ui_map_root') else workspace/'map'
    script = workspace/'src/h7_robot_bringup/scripts/pool_ui_gateway'
    if not script.is_file():
        script = Path(get_package_prefix('h7_robot_bringup'))/'lib/h7_robot_bringup/pool_ui_gateway'
    if not script.is_file():
        raise ValueError('UI gateway missing: update or rebuild h7_robot_bringup')
    port = int(value('ui_port'))
    if not 1 <= port <= 65535:
        raise ValueError('ui_port must be in 1..65535')
    under = []
    if value('start_under') == 'true':
        under_port = int(value('under_ui_port'))
        if not 1 <= under_port <= 65535 or under_port == port:
            raise ValueError('under_ui_port must be distinct and in 1..65535')
        under = ['--under-port', str(under_port)]
    return ExecuteProcess(cmd=[sys.executable, str(script), '--workspace', str(workspace),
        '--map-root', str(root), '--bind', value('ui_bind'), '--port', str(port), *under],
        name='pool_ui_gateway', output='screen', respawn=True, respawn_delay=3.,
        sigterm_timeout='20', sigkill_timeout='5')


def robot_nodes(context):
    value = lambda key: LaunchConfiguration(key).perform(context)
    sim = {"use_sim_time": value("use_sim_time") == "true"}
    if value("serial_enabled") == "true" and sim["use_sim_time"]:
        raise ValueError("serial hardware cannot use simulated time")
    mounting = yaml.safe_load(Path(value("mounting_config")).read_text())
    base, lidar, sensor = (mounting[k] for k in ("base_frame", "lidar_frame", "sensor_frame"))
    if not all((base, lidar, sensor)) or base == lidar or base == sensor:
        raise ValueError("mounting requires distinct base and sensor frames")
    result = [LogInfo(msg="Robot devices: MID360 and one ROS H7 bridge; no map required. "
                      "Mapping, localization and bow coverage reuse these devices.")]
    if value("publish_sensor_alias") == "true" and sensor != lidar:
        result.append(sensor_alias_node(lidar, sensor, sim))
    under_options = {"start_under": value("start_under") == "true", "under_config": ""}
    if under_options["start_under"]:
        under_config = value("under_config") or str(Path(get_package_share_directory("h7_robot_bringup")) / "config.json")
        if not Path(under_config).is_file():
            raise ValueError("underwater bridge configuration not found: " + under_config)
        under_options["under_config"] = under_config
        result.append(LogInfo(msg="Underwater /under and UI endpoints share the surface RS485 owner; "
                                  "no second serial device is opened."))
    devices = [bridge_node(value, sim, under_options)]
    if value("start_lidar") == "true":
        # The guard waits/retries only the lidar; UI and serial control remain
        # reachable if its network is late or the SDK fails initialization.
        result.append(lidar_node(value("lidar_config"), value("cloud_topic"), value("imu_topic"), sensor, sim))
    if value('start_ui') == 'true':
        # Independently restarted: map UI failure must not tear down manual
        # control. Bridge failure still shuts down the entire base launch.
        result.append(ui_gateway_process(value))
    for device in devices:
        # A dead device must not leave an apparently healthy base launch running.
        # A new launch starts neutral; autonomous tasks still require explicit start.
        result.append(RegisterEventHandler(OnProcessExit(target_action=device,
            on_exit=lambda event, ctx: [] if ctx.is_shutdown else [
                LogInfo(msg=f"Robot device exited: {event.process_name} "
                        f"(code {event.returncode}); shutting down robot devices."),
                EmitEvent(event=Shutdown(reason=f"Robot device exited: {event.process_name}"))])))
        result.append(device)
    return result


def localization_launch_description():
    share = Path(get_package_share_directory("h7_robot_bringup"))
    defaults = dict(map_root=str(default_map_root()),
                    map_name=DEFAULT_MAP_NAME, map_dir="", geometry_file="",
                    map_slice_min_height="-0.10", map_slice_max_height="0.20", map_roi_margin="2.0",
                    projection_config=str(share/"config/mid360.yaml"),
                    mounting_config=str(mounting_file()),
                    fastlio_config="", lidar_config="", odom_topic="/lidar_localization",
                    scan_topic="/pool_cleaning/scan", cloud_topic="/livox/lidar", imu_topic="/livox/imu",
                    start_lidar="false", start_localization="false",
                    start_projection="true", start_rviz="false",
                    use_sim_time="false", publish_sensor_alias="true")
    booleans = {k for k, v in defaults.items() if v in ("true", "false")}
    arguments = [DeclareLaunchArgument(k, default_value=v,
                 **({"choices": ["true", "false"]} if k in booleans else {})) for k, v in defaults.items()]
    # An existing localizer already owns the mounting TF in this workspace.
    arguments.append(DeclareLaunchArgument("publish_mount_tf",
        default_value=LaunchConfiguration("start_localization"), choices=["true", "false"]))
    return LaunchDescription([*arguments, OpaqueFunction(function=localization_nodes)])


def localization_nodes(context):
    value = lambda key: LaunchConfiguration(key).perform(context)
    enabled = lambda key: value(key) == "true"
    share = Path(get_package_share_directory("h7_robot_bringup"))
    map_dir = Path(value("map_dir") or str(Path(value("map_root"))/value("map_name"))).expanduser()
    geometry_file = value("geometry_file")
    if not geometry_file:
        beside = map_dir/"pool_geometry.yaml"
        packaged = share/"config/maps"/(map_dir.name+".yaml")
        if beside.is_file():
            geometry_file = str(beside)
        elif packaged.is_file():
            geometry_file = str(packaged)
    map_slice = {k: float(value(k)) for k in (
        "map_slice_min_height", "map_slice_max_height", "map_roi_margin")}
    directory = map_dir.resolve()
    settings = read_geometry(directory, geometry_file)
    sim = {"use_sim_time": enabled("use_sim_time")}
    mounting = yaml.safe_load(Path(value("mounting_config")).read_text())
    base, lidar, sensor = (mounting[k] for k in ("base_frame", "lidar_frame", "sensor_frame"))
    if len({base, lidar}) != 2 or not all((base, lidar, sensor)):
        raise ValueError("mounting requires distinct base and lidar frames")
    result = [LogInfo(msg=f"Localization map: {directory}")]
    if enabled("publish_mount_tf"):
        result.append(mounting_node(mounting, sim, name="pool_base_to_lidar"))
    if enabled("publish_sensor_alias") and sensor != lidar:
        if sensor == base:
            raise ValueError("sensor alias cannot be base_frame")
        result.append(sensor_alias_node(lidar, sensor, sim))
    if enabled("start_lidar"):
        result.append(lidar_node(value("lidar_config"), value("cloud_topic"), value("imu_topic"), sensor, sim))
    if enabled("start_projection"):
        result.append(Node(package="h7_robot_bringup", executable="pool_mid360", name="pool_mid360",
            parameters=[value("projection_config"), sim,
                        {"base_frame": base, "cloud_topic": value("cloud_topic"), "scan_topic": value("scan_topic")}]))
    own_localizer = enabled("start_localization")
    odom_topic = "/pool_cleaning/lidar_odometry" if own_localizer else value("odom_topic")
    if own_localizer:
        result.append(localization_node(config=value("fastlio_config"), parameters=[sim, {
                "map_path": str(directory), "map_name": ".", "map_frame": settings.get("map_frame", "map"),
                "lidar_topic": value("cloud_topic"), "imu_topic": value("imu_topic"),
                # Request the lidar pose itself: lookup(lidar,lidar) is identity.
                # This avoids FASTLIO's one-shot external-TF caching race; the
                # manager retries the mounting lookup and publishes base TF.
                "lidar_frame": lidar, "baselink_frame": lidar,
                "lidar_tf_broadcast": False, "imu_tf_broadcast": False}],
            remappings=[("/lidar_localization", odom_topic),
                        ("/imu_localization", "/pool_cleaning/lidar_imu_odometry")]))
    result.append(Node(package="h7_robot_bringup", executable="pool_localization",
        name="pool_localization_manager", output="screen",
        parameters=[str(Path(get_package_share_directory("fastlio_localization"))/"config/localization.yaml"), sim, {
            "map_dir": str(directory), "geometry_file": str(geometry_file),
            **map_slice,
            "base_frame": base, "odom_topic": odom_topic,
            "scan_topic": value("scan_topic"), "publish_base_tf": own_localizer}]))
    if enabled("start_rviz"):
        result.append(Node(package="rviz2", executable="rviz2", name="pool_rviz2", parameters=[sim],
                           arguments=["-d", str(share/"config/pool_localization.rviz")]))
    return result
