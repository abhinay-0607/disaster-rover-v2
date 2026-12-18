from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    use_auto_viewer = LaunchConfiguration('use_auto_viewer', default='true')

    node_names = [
        'victim_detector',
        'obstacle_detector',
        'mission_manager',
        'autonomous_explorer',
        'victim_approach',
        'backpack_approach',
        'backpack_pickup',
        'backpack_follower',
        'ambulance_reacher',
    ]

    return LaunchDescription([
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
        SetEnvironmentVariable(
            'CYCLONEDDS_URI',
            '<CycloneDDS><Domain><General><Interfaces>'
            '<NetworkInterface name="lo" priority="default" multicast="default"/>'
            '</Interfaces></General></Domain></CycloneDDS>'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock'
        ),
        DeclareLaunchArgument(
            'use_auto_viewer',
            default_value='true',
            description='Open Gazebo GUI viewer only during APPROACH_VICTIM'
        ),
        *[
            Node(
                package='disaster_rover_ai',
                executable=exec_name,
                parameters=[{'use_sim_time': use_sim_time}],
                output='screen'
            )
            for exec_name in node_names
        ],
        Node(
            package='disaster_rover_ai',
            executable='live_viewer',
            condition=IfCondition(use_auto_viewer),
            parameters=[{
                'use_sim_time': use_sim_time,
                'active_states': [
                    'APPROACH_VICTIM',
                    'GO_TO_BACKPACK',
                    'PICKUP_BACKPACK',
                    'GO_TO_AMBULANCE',
                ],
            }],
            output='screen'
        ),
    ])
