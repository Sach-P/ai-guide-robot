import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource


def validate_map(context):
    map_path = LaunchConfiguration('map').perform(context)
    if not map_path or not os.path.isfile(map_path):
        raise RuntimeError(
            'AMCL requires an existing map YAML file; pass map:=/absolute/path/to/map.yaml'
        )
    return []


def generate_launch_description():

    pkg_bringup = get_package_share_directory('robot_bringup')
    pkg_nav2 = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')
    use_amcl = LaunchConfiguration('use_amcl')
    params_file = os.path.join(pkg_bringup, 'config', 'nav2_params.yaml')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true'
    )

    pit_detector = Node(
        package='pit_detection',
        executable='pit_detector',
        name='pit_detector',
        output='screen',
        parameters=[{"use_sim_time": True}],
    )


    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, 'launch', 'slam.launch.py')
        ),
        condition=UnlessCondition(use_amcl),
    )

    sim_for_amcl = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, 'launch', 'sim.launch.py')
        ),
        condition=IfCondition(use_amcl),
        launch_arguments={
            'rviz': LaunchConfiguration('rviz'),
            'world': LaunchConfiguration('world'),
            'x': LaunchConfiguration('x'),
            'y': LaunchConfiguration('y'),
            'z': LaunchConfiguration('z'),
            'publish_static_map_tf': 'false',
        }.items(),
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2, 'launch', 'localization_launch.py')
        ),
        condition=IfCondition(use_amcl),
        launch_arguments={
            'map': map_yaml,
            'use_sim_time': use_sim_time,
            'params_file': params_file,
            'use_composition': 'False',
        }.items(),
    )

    nav2 = TimerAction(
        period = 4.0,

        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_bringup, 'launch', 'nav2_navigation.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'params_file': params_file,
                }.items()
            )
        ],
    )




    return LaunchDescription([
        declare_use_sim_time,
        DeclareLaunchArgument('use_amcl', default_value='false',
            description='Localize against a saved map instead of running SLAM'),
        DeclareLaunchArgument('map', default_value='',
            description='Path to a saved map YAML file (required for AMCL)'),
        DeclareLaunchArgument('rviz', default_value='true',
            description='Launch RViz2'),
        DeclareLaunchArgument('world', default_value='',
            description='Path to SDF world'),
        DeclareLaunchArgument('x', default_value='-2.74', description='Spawn X'),
        DeclareLaunchArgument('y', default_value='-0.46', description='Spawn Y'),
        DeclareLaunchArgument('z', default_value='0', description='Spawn Z'),
        OpaqueFunction(function=validate_map, condition=IfCondition(use_amcl)),

        #pit_detector,

        slam,
        sim_for_amcl,
        localization,

        nav2,
    ])