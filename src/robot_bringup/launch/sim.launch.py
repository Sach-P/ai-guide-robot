import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, TimerAction,
    OpaqueFunction, ExecuteProcess
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory("rc_car_description")
    bringup_pkg = get_package_share_directory("robot_bringup")

    use_rviz  = LaunchConfiguration("rviz").perform(context)
    publish_static_map_tf = LaunchConfiguration("publish_static_map_tf")
    world_arg = LaunchConfiguration("world").perform(context)
    x_pos     = LaunchConfiguration("x").perform(context)
    y_pos     = LaunchConfiguration("y").perform(context)
    z_pos     = LaunchConfiguration("z").perform(context)

    world_path = world_arg if world_arg else \
        os.path.join(pkg, "worlds", "building_demo.world")

    xacro_file = os.path.join(pkg, "urdf", "rc_car.urdf.xacro")
    robot_description = ParameterValue(
        Command(["xacro ", xacro_file]), value_type=str
    )

    # ── 1. Robot State Publisher ───────────────────────────────
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": True,
        }],
    )

    # ── 2. Gazebo ──────────────────────────────────────────────
    # gz sim only searches GZ_SIM_SYSTEM_PLUGIN_PATH for system plugins
    # (e.g. gz_ros2_control), so reuse LD_LIBRARY_PATH which already
    # contains /opt/ros/<distro>/lib where the .so files are installed.
    gz_plugin_path = os.pathsep.join(filter(None, [
        os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", ""),
        os.environ.get("LD_LIBRARY_PATH", ""),
    ]))
    gazebo = ExecuteProcess(
        cmd=[
            "gz", "sim", "-v", "4", "-r",
            "--gui-config",
            os.path.join(bringup_pkg, "config", "gazebo_gui.config"),
            world_path,
        ],
        output="screen",
        additional_env={"GZ_SIM_SYSTEM_PLUGIN_PATH": gz_plugin_path},
    )

    # ── 3. Spawn robot (delayed for Gazebo to start) ────────────
    spawn = TimerAction(
        period=7.0,
        actions=[Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-topic", "robot_description",
                "-name",  "rc_car",
                "-x", x_pos,
                "-y", y_pos,
                "-z", z_pos,
            ],
            output="screen",
            parameters=[{"use_sim_time": True}],
        )],
    )

    # ── 4. ROS <-> Gazebo bridge ───────────────────────────────
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU",
            # Raw wheel odometry is an input to the EKF.
            "/model/rc_car/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/model/rc_car/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            # model pose mapping for direct rc_car chassis pose
            "/model/rc_car/pose@geometry_msgs/msg/Pose[gz.msgs.Pose",
            # map Gazebo dynamic_pose (per-entity poses) into ROS PoseArray for reliable chassis sampling
            "/world/cat_robotics_world/dynamic_pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V",
            "/world/cat_robotics_world/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V",
            # joint states
            "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",


            # 2D LiDAR — LaserScan
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            # Camera image
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            # Camera info
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            # Depth camera streams
            '/depth_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/depth_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/depth_camera/depth_image/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
        ],
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    # ── 6. Static TF: map -> odom (only without SLAM or AMCL) ──
    map_to_odom = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="map_to_odom",
        arguments=["0", "0", "0", "0", "0", "0", "map", "odom"],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(publish_static_map_tf),
    )

    world_frame = 'odom'

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,

            # INPUT
            'odom0': '/model/rc_car/odometry',

            'odom0_config': [
                False, False, False,  # x, y, z
                False, False, False,  # roll, pitch, yaw
                True,  False, False,  # vx, vy, vz
                False, False, False,  # vroll, vpitch, vyaw
                False, False, False,  # ax, ay, az
            ],
            'odom0_queue_size': 10,
            'odom0_differential': False,

            'imu0': '/imu/data',
            'imu0_config': [
                False, False, False,  # x, y, z
                False, False, False,  # roll, pitch, yaw
                False, False, False,  # vx, vy, vz
                False, False, True,   # vroll, vpitch, vyaw
                False, False, False,  # ax, ay, az
            ],
            'imu0_queue_size': 10,
            'imu0_differential': False,
            'imu0_remove_gravitational_acceleration': True,

            # FRAMES
            'base_link_frame': 'base_footprint',
            'odom_frame': 'odom',
            'world_frame': world_frame,

            # OUTPUT
            'publish_tf': True,
            'publish_acceleration': False,

            # SETTINGS
            'two_d_mode': True,
            'frequency': 50.0,
            'sensor_timeout': 0.1,
        }],
    )

    cmd_vel_relay = Node(
        package='topic_tools',
        executable='relay',
        arguments=[
            '/cmd_vel',
            '/model/rc_car/cmd_vel'
        ],
        parameters=[{'use_sim_time': True}],
    )

    pose_odom_logger = Node(
        package='robot_bringup',
        executable='log_pose_odom.py',
        name='pose_odom_logger',
        output='screen',
        arguments=['--output', '/tmp/odom_pose_sync.csv'],
        parameters=[{'use_sim_time': True}],
    )

    # ── 8. RViz ────────────────────────────────────────────────
    rviz_config = os.path.join(pkg, "rviz", "rc_car.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    nodes = [
        robot_state_publisher,
        gazebo,
        spawn,
        bridge,
        ekf_node,
        map_to_odom,
        cmd_vel_relay,
    ]
    if use_rviz == "true":
        nodes.append(rviz_node)

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("rviz",  default_value="true",
            description="Launch RViz2"),
        DeclareLaunchArgument("publish_static_map_tf", default_value="true",
            description="Publish a static map->odom transform; disable when using SLAM or AMCL"),
        DeclareLaunchArgument("world", default_value="",
            description="Path to SDF world"),
        DeclareLaunchArgument("x",     default_value="-2.74",
            description="Spawn X"),
        DeclareLaunchArgument("y",     default_value="-0.46",
            description="Spawn Y"),
        DeclareLaunchArgument("z",     default_value="0",
            description="Spawn Z"),
        OpaqueFunction(function=launch_setup),
    ])
