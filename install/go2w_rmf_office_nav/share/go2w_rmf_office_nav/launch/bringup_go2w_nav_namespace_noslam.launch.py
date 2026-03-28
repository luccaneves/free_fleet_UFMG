import os
import copy
import yaml
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap

from launch_ros.actions import Node, PushRosNamespace, SetParameter


# ============================================================================ #
# Helpers                                                                      #
# ============================================================================ #

def _make_rviz_config(template_path: str, namespace: str) -> str:
    with open(template_path, "r") as f:
        content = f.read()

    content = content.replace("NS", namespace)

    tmp = tempfile.NamedTemporaryFile(
        mode="w",
        suffix=f"_{namespace}.rviz",
        delete=False,
    )
    tmp.write(content)
    tmp.close()
    return tmp.name


def _render_xacro_to_urdf(xacro_file: str, namespace: str, tf_prefix: str) -> str:
    cmd = [
        "xacro",
        xacro_file,
        f"tf_prefix:={tf_prefix}",
        f"robot_namespace:={namespace}",
    ]

    urdf_xml = subprocess.check_output(cmd, text=True)

    tmp = tempfile.NamedTemporaryFile(
        mode="w",
        suffix=f"_{namespace}.urdf",
        delete=False,
    )
    tmp.write(urdf_xml)
    tmp.close()
    return tmp.name


def _load_yaml(path: str):
    with open(path, "r") as f:
        return yaml.safe_load(f)


def _dump_yaml_temp(data, suffix: str) -> str:
    tmp = tempfile.NamedTemporaryFile(mode="w", suffix=suffix, delete=False)
    yaml.safe_dump(data, tmp, sort_keys=False)
    tmp.close()
    return tmp.name


def _set_path(dct, path, value):
    cur = dct
    for key in path[:-1]:
        if key not in cur:
            raise KeyError(f"Missing config path element: {key} in path {path}")
        cur = cur[key]
    if path[-1] not in cur:
        raise KeyError(f"Missing config leaf: {path[-1]} in path {path}")
    cur[path[-1]] = value


def _wrap_under_namespace(data: dict, namespace: str) -> dict:
    return {namespace: data}


def _patch_slam_yaml(src_path: str, namespace: str, use_sim_time_bool: bool) -> str:
    patched = copy.deepcopy(_load_yaml(src_path))

    abs_map_frame = f"{namespace}/map"
    abs_odom_frame = f"{namespace}/odom"
    abs_base_frame = f"{namespace}/base"
    abs_scan_topic = f"/{namespace}/scan"

    _set_path(patched, ["slam_toolbox", "ros__parameters", "odom_frame"], abs_odom_frame)
    _set_path(patched, ["slam_toolbox", "ros__parameters", "map_frame"], abs_map_frame)
    _set_path(patched, ["slam_toolbox", "ros__parameters", "base_frame"], abs_base_frame)
    _set_path(patched, ["slam_toolbox", "ros__parameters", "scan_topic"], abs_scan_topic)
    _set_path(patched, ["slam_toolbox", "ros__parameters", "transform_publish_period"], 0.05)

    patched["slam_toolbox"]["ros__parameters"]["use_sim_time"] = use_sim_time_bool

    wrapped = _wrap_under_namespace(patched, namespace)
    return _dump_yaml_temp(wrapped, suffix=f"_{namespace}_slam.yaml")


def _patch_nav2_yaml(src_path: str, namespace: str, use_sim_time_bool: bool) -> str:
    patched = copy.deepcopy(_load_yaml(src_path))

    abs_map_frame = f"{namespace}/map"
    abs_odom_frame = f"{namespace}/odom"
    abs_base_frame = f"{namespace}/base"
    abs_scan_topic = f"/{namespace}/scan"
    abs_odom_topic = f"/{namespace}/odom"
    abs_map_topic = f"/{namespace}/map"

    _set_path(patched, ["bt_navigator", "ros__parameters", "global_frame"], abs_map_frame)
    _set_path(patched, ["bt_navigator", "ros__parameters", "robot_base_frame"], abs_base_frame)
    _set_path(patched, ["bt_navigator", "ros__parameters", "odom_topic"], abs_odom_topic)
    patched["bt_navigator"]["ros__parameters"]["use_sim_time"] = use_sim_time_bool

    patched["controller_server"]["ros__parameters"]["use_sim_time"] = use_sim_time_bool

    _set_path(
        patched,
        ["local_costmap", "local_costmap", "ros__parameters", "global_frame"],
        abs_odom_frame,
    )
    _set_path(
        patched,
        ["local_costmap", "local_costmap", "ros__parameters", "robot_base_frame"],
        abs_base_frame,
    )
    _set_path(
        patched,
        ["local_costmap", "local_costmap", "ros__parameters", "obstacle_layer", "scan", "topic"],
        abs_scan_topic,
    )
    patched["local_costmap"]["local_costmap"]["ros__parameters"]["use_sim_time"] = use_sim_time_bool

    _set_path(
        patched,
        ["global_costmap", "global_costmap", "ros__parameters", "global_frame"],
        abs_map_frame,
    )
    _set_path(
        patched,
        ["global_costmap", "global_costmap", "ros__parameters", "robot_base_frame"],
        abs_base_frame,
    )
    _set_path(
        patched,
        ["global_costmap", "global_costmap", "ros__parameters", "static_layer", "map_topic"],
        abs_map_topic,
    )
    _set_path(
        patched,
        ["global_costmap", "global_costmap", "ros__parameters", "obstacle_layer", "scan", "topic"],
        abs_scan_topic,
    )
    patched["global_costmap"]["global_costmap"]["ros__parameters"]["use_sim_time"] = use_sim_time_bool

    patched["map_saver"]["ros__parameters"]["use_sim_time"] = use_sim_time_bool
    patched["planner_server"]["ros__parameters"]["use_sim_time"] = use_sim_time_bool
    patched["smoother_server"]["ros__parameters"]["use_sim_time"] = use_sim_time_bool

    _set_path(patched, ["behavior_server", "ros__parameters", "local_frame"], abs_odom_frame)
    _set_path(patched, ["behavior_server", "ros__parameters", "global_frame"], abs_map_frame)
    _set_path(patched, ["behavior_server", "ros__parameters", "robot_base_frame"], abs_base_frame)
    patched["behavior_server"]["ros__parameters"]["use_sim_time"] = use_sim_time_bool

    _set_path(patched, ["velocity_smoother", "ros__parameters", "odom_topic"], abs_odom_topic)
    patched["velocity_smoother"]["ros__parameters"]["use_sim_time"] = use_sim_time_bool

    _set_path(patched, ["collision_monitor", "ros__parameters", "base_frame_id"], abs_base_frame)
    _set_path(patched, ["collision_monitor", "ros__parameters", "odom_frame_id"], abs_odom_frame)
    _set_path(patched, ["collision_monitor", "ros__parameters", "scan", "topic"], abs_scan_topic)
    patched["collision_monitor"]["ros__parameters"]["use_sim_time"] = use_sim_time_bool

    wrapped = _wrap_under_namespace(patched, namespace)
    return _dump_yaml_temp(wrapped, suffix=f"_{namespace}_nav2.yaml")


def _patch_laser_filter_yaml(src_path: str, namespace: str, use_sim_time_bool: bool) -> str:
    patched = copy.deepcopy(_load_yaml(src_path))

    abs_lidar_frame = f"{namespace}/lidar"

    _set_path(
        patched,
        ["scan_to_scan_filter_chain", "ros__parameters", "filter1", "params", "box_frame"],
        abs_lidar_frame,
    )
    patched["scan_to_scan_filter_chain"]["ros__parameters"]["use_sim_time"] = use_sim_time_bool

    wrapped = _wrap_under_namespace(patched, namespace)
    return _dump_yaml_temp(wrapped, suffix=f"_{namespace}_laser_filter.yaml")


# ============================================================================ #
# Launch setup                                                                 #
# ============================================================================ #

def launch_setup(context, *args, **kwargs):
    namespace = LaunchConfiguration("namespace").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context)
    spawn_x = LaunchConfiguration("spawn_x").perform(context)
    spawn_y = LaunchConfiguration("spawn_y").perform(context)
    spawn_z = LaunchConfiguration("spawn_z").perform(context)
    spawn_yaw = LaunchConfiguration("spawn_yaw").perform(context)

    use_sim_time_bool = use_sim_time.lower() == "true"

    tf_prefix = f"{namespace}/"
    abs_map_frame = f"{namespace}/map"
    abs_odom_frame = f"{namespace}/odom"
    abs_base_frame = f"{namespace}/base"
    abs_lidar_frame = f"{namespace}/lidar"

    abs_scan_topic = f"/{namespace}/scan"
    abs_scan_raw_topic = f"/{namespace}/scan_raw"
    abs_odom_topic = f"/{namespace}/odom"
    abs_map_topic = f"/{namespace}/map"

    pkg_dir = get_package_share_directory("go2w_office_sim")
    ros_gz_sim_dir = get_package_share_directory("ros_gz_sim")

    xacro_file = os.path.join(pkg_dir, "urdf", "go2w_gz.urdf.xacro")
    world_file = os.path.join(pkg_dir, "worlds", "office.sdf")
    nav2_params_file = os.path.join(pkg_dir, "config", "nav2_params.yaml")
    slam_params_file = os.path.join(pkg_dir, "config", "slam_params_nomap.yaml")
    laser_filter_file = os.path.join(pkg_dir, "config", "laser_filter.yaml")
    rviz_template = os.path.join(pkg_dir, "rviz", "nav2.rviz")
    map_save_path = os.path.join(pkg_dir, "config", "map_save", "office_map")

    rviz_config_file = _make_rviz_config(rviz_template, namespace)
    robot_urdf_file = _render_xacro_to_urdf(xacro_file, namespace, tf_prefix)
    patched_nav2_yaml = _patch_nav2_yaml(nav2_params_file, namespace, use_sim_time_bool)
    patched_slam_yaml = _patch_slam_yaml(slam_params_file, namespace, use_sim_time_bool)
    patched_laser_filter_yaml = _patch_laser_filter_yaml(
        laser_filter_file, namespace, use_sim_time_bool
    )

    remappings = [
        ("/tf", "tf"),
        ("/tf_static", "tf_static"),
    ]

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": f"-r {world_file}"}.items(),
    )

    with open(robot_urdf_file, "r") as f:
        robot_description_xml = f.read()

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace=namespace,
        parameters=[
            {
                "robot_description": robot_description_xml,
                "use_sim_time": use_sim_time_bool,
            }
        ],
        remappings=remappings,
        output="screen",
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-world", "sim_world",
            "-file", robot_urdf_file,
            "-name", namespace,
            "-x", spawn_x,
            "-y", spawn_y,
            "-z", spawn_z,
            "-Y", spawn_yaw,
            "-allow_renaming", "false",
        ],
        output="screen",
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            f"/{namespace}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            f"/{namespace}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            f"/{namespace}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
            f"/{namespace}/pointcloud_raw/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
            f"/{namespace}/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU",
            f"/{namespace}/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
        ],
    )

    pointcloud_to_scan = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        namespace=namespace,
        parameters=[
            {
                "use_sim_time": use_sim_time_bool,
                "target_frame": abs_lidar_frame,
                "min_height": -0.1,
                "max_height": 0.3,
                "angle_min": -3.14159,
                "angle_max": 3.14159,
                "angle_increment": 0.00872665,
                "scan_time": 0.1,
                "range_min": 0.05,
                "range_max": 30.0,
                "inf_epsilon": 1.0,
                "use_inf": True,
            }
        ],
        remappings=remappings + [
            ("cloud_in", "pointcloud_raw/points"),
            ("scan", "scan_raw"),
        ],
        output="screen",
    )

    scan_filter = Node(
        package="laser_filters",
        executable="scan_to_scan_filter_chain",
        namespace=namespace,
        parameters=[patched_laser_filter_yaml],
        remappings=remappings + [
            ("scan", "scan_raw"),
            ("scan_filtered", "scan"),
        ],
        output="screen",
    )

    slam_toolbox = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        namespace=namespace,
        output="screen",
        parameters=[patched_slam_yaml],
        remappings=[
            ("/tf", "tf"),
            ("/tf_static", "tf_static"),
            ("/scan", "scan"),
            ("/map", "map"),
            ("/map_updates", "map_updates"),
        ],
    )
    

    
    slam_toolbox_dir = get_package_share_directory("slam_toolbox")

    slam_toolbox = GroupAction([
        PushRosNamespace(namespace),

        SetRemap(src="/tf", dst="tf"),
        SetRemap(src="/tf_static", dst="tf_static"),
        SetRemap(src="/scan", dst="scan"),
        SetRemap(src="/map", dst="map"),
        SetRemap(src="/map_updates", dst="map_updates"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_toolbox_dir, "launch", "online_async_launch.py")  # <-- important
            ),
            launch_arguments={
                "use_sim_time": "true",
                "slam_params_file": patched_slam_yaml,  # <-- FIXED
            }.items(),
        ),
    ])

    slam_lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_slam",
        namespace=namespace,
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time_bool,
            "autostart": True,
            "node_names": ["slam_toolbox"],
            "bond_timeout": 0.0,
        }],
    )

    nav2_lifecycle_nodes = [
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        "velocity_smoother",
        "collision_monitor",
        "bt_navigator",
    ]

    nav2_nodes = GroupAction([
        PushRosNamespace(namespace),
        SetParameter("use_sim_time", use_sim_time_bool),

        Node(
            package="nav2_controller",
            executable="controller_server",
            output="screen",
            parameters=[patched_nav2_yaml],
            remappings=remappings + [("cmd_vel", "cmd_vel_nav")],
        ),
        Node(
            package="nav2_smoother",
            executable="smoother_server",
            name="smoother_server",
            output="screen",
            parameters=[patched_nav2_yaml],
            remappings=remappings,
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[patched_nav2_yaml],
            remappings=remappings,
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=[patched_nav2_yaml],
            remappings=remappings + [("cmd_vel", "cmd_vel_nav")],
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[patched_nav2_yaml],
            remappings=remappings,
        ),
        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            output="screen",
            parameters=[patched_nav2_yaml],
            remappings=remappings + [
                ("cmd_vel", "cmd_vel_nav"),
                ("cmd_vel_smoothed", "cmd_vel"),
            ],
        ),
        Node(
            package="nav2_collision_monitor",
            executable="collision_monitor",
            name="collision_monitor",
            output="screen",
            parameters=[patched_nav2_yaml],
            remappings=remappings,
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time_bool,
                "autostart": True,
                "node_names": nav2_lifecycle_nodes,
            }],
        ),
    ])

    load_map = ExecuteProcess(
        cmd=[
            "ros2", "service", "call",
            f"/{namespace}/slam_toolbox/deserialize_map",
            "slam_toolbox/srv/DeserializePoseGraph",
            f"{{filename: '{map_save_path}', match_type: 0}}",
        ],
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        namespace=namespace,
        output="screen",
        arguments=["-d", rviz_config_file],
        parameters=[{"use_sim_time": use_sim_time_bool}],
        remappings=remappings,
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    info = LogInfo(
        msg=(
            f"\n\n{'='*60}\n"
            f" GO2W Sim — namespace: {namespace}\n"
            f" URDF file     : {robot_urdf_file}\n"
            f" Nav2 yaml     : {patched_nav2_yaml}\n"
            f" SLAM yaml     : {patched_slam_yaml}\n"
            f" Laser yaml    : {patched_laser_filter_yaml}\n"
            f" Base frame    : {abs_base_frame}\n"
            f" Odom frame    : {abs_odom_frame}\n"
            f" Map frame     : {abs_map_frame}\n"
            f" Lidar frame   : {abs_lidar_frame}\n"
            f" Scan raw      : {abs_scan_raw_topic}\n"
            f" Scan          : {abs_scan_topic}\n"
            f" Odom          : {abs_odom_topic}\n"
            f" Map           : {abs_map_topic}\n"
            f"{'='*60}\n"
        )
    )

    return [
        robot_state_publisher,
        TimerAction(period=24.0, actions=[spawn_robot]),
        TimerAction(period=26.0, actions=[bridge]),
        TimerAction(period=26.5, actions=[pointcloud_to_scan]),
        TimerAction(period=27.0, actions=[scan_filter]),
        TimerAction(period=32.0, actions=[slam_toolbox]),
        TimerAction(period=34.0, actions=[slam_lifecycle_manager]),
        TimerAction(period=36.0, actions=[nav2_nodes]),
        TimerAction(period=52.0, actions=[rviz_node]),
        info,
    ]


def generate_launch_description():
    declare_args = [
        DeclareLaunchArgument("namespace", default_value="robot1"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("spawn_x", default_value="9.0"),
        DeclareLaunchArgument("spawn_y", default_value="-5.0"),
        DeclareLaunchArgument("spawn_z", default_value="0.3"),
        DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
    ]

    gz_partition = SetEnvironmentVariable(
        "GZ_PARTITION",
        LaunchConfiguration("namespace"),
    )

    stdout_linebuf = SetEnvironmentVariable(
        "RCUTILS_LOGGING_BUFFERED_STREAM",
        "1",
    )

    return LaunchDescription([
        *declare_args,
        stdout_linebuf,
        OpaqueFunction(function=launch_setup),
    ])