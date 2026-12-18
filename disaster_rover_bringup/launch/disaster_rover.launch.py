import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():

    description_pkg = get_package_share_directory('disaster_rover_description')
    bringup_pkg = get_package_share_directory('disaster_rover_bringup')
    cartographer_pkg = get_package_share_directory('disaster_rover_cartographer')
    ai_pkg = get_package_share_directory('disaster_rover_ai')

    urdf_path = os.path.join(description_pkg, 'urdf', 'rover.urdf.xacro')
    world_path = os.path.join(description_pkg, 'worlds', 'testworld1.sdf')
    rviz_config = os.path.join(description_pkg, 'rviz', 'disaster_rover.rviz')
    bridge_path = os.path.join(bringup_pkg, 'config', 'ros_gz_bridge.yaml')

    gazebo_launch = os.path.join(
        get_package_share_directory('ros_gz_sim'),
        'launch',
        'gz_sim.launch.py'
    )
    cartographer_launch = os.path.join(cartographer_pkg, 'launch', 'cartographer.launch.py')
    ai_launch = os.path.join(ai_pkg, 'launch', 'disaster_ai.launch.py')

    use_slam = LaunchConfiguration('use_slam')
    use_ai = LaunchConfiguration('use_ai')
    use_rviz = LaunchConfiguration('use_rviz')
    headless = LaunchConfiguration('headless')
    use_auto_viewer = LaunchConfiguration('use_auto_viewer')

    robot_description = subprocess.check_output(['xacro', urdf_path]).decode('utf-8')

    gz_args = PythonExpression([
        "'", world_path, " -r -s --headless-rendering' if '", headless, "' == 'true' else '", world_path, " -r'"
    ])

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }],
        output='screen'
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_launch),
        launch_arguments={'gz_args': gz_args}.items()
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'disaster_rover',
            '-x', '0',
            '-y', '0',
            '-z', '0.5'
        ],
        output='screen'
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': bridge_path,
            'use_sim_time': True
        }],
        output='screen'
    )

    cartographer = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(cartographer_launch),
        condition=IfCondition(use_slam),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    ai_mission = TimerAction(
        period=6.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(ai_launch),
                condition=IfCondition(use_ai),
                launch_arguments={
                    'use_sim_time': 'true',
                    'use_auto_viewer': use_auto_viewer,
                }.items()
            )
        ]
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
        output='screen'
    )

    return LaunchDescription([
        # Ensure gz-transport and CycloneDDS use loopback even if VPN/Wi-Fi changes.
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
        SetEnvironmentVariable(
            'CYCLONEDDS_URI',
            '<CycloneDDS><Domain><General><Interfaces>'
            '<NetworkInterface name="lo" priority="default" multicast="default"/>'
            '</Interfaces></General></Domain></CycloneDDS>'
        ),
        DeclareLaunchArgument('use_slam', default_value='true'),
        DeclareLaunchArgument('use_ai', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('use_auto_viewer', default_value='true'),
        robot_state_publisher,
        gazebo,
        spawn_robot,
        bridge,
        cartographer,
        ai_mission,
        rviz,
    ])
