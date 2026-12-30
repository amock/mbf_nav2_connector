import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():
    launch_args = [
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock if true'
        ),
    ]
    
    use_sim_time = LaunchConfiguration('use_sim_time')
    
    # Get config file path
    mbf_nav2_config = os.path.join(
        get_package_share_directory('mbf_nav2_connector'),
        'config',
        'mbf_nav2_connector.yaml'
    )
    
    # MBF node with Nav2 connector plugins
    mbf_nav2 = Node(
        name='mbf_nav2',
        package='mbf_simple_nav',
        executable='mbf_simple_nav_node',
        output='screen',
        parameters=[
            mbf_nav2_config,
            {'use_sim_time': use_sim_time}
        ],
        # Do not remap ~/cmd_vel to /cmd_vel: Nav2 commands the robot itself, MBF only publishes
        # zero velocities here. Both use TwistStamped on Lyrical, so the zeros would stop the robot.
    )
    
    return LaunchDescription(
        launch_args + [
            mbf_nav2,
        ]
    )
