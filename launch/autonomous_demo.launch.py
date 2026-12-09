"""Launch the autonomous robot demonstration."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Create the launch description."""
    goal_x = LaunchConfiguration('goal_x')
    goal_y = LaunchConfiguration('goal_y')
    waypoints = LaunchConfiguration('waypoints')
    return LaunchDescription([
        DeclareLaunchArgument('goal_x', default_value='5.0'),
        DeclareLaunchArgument('goal_y', default_value='0.0'),
        DeclareLaunchArgument('waypoints', default_value=''),
        DeclareLaunchArgument('world', default_value='clear'),
        DeclareLaunchArgument('avoidance', default_value='true'),
        DeclareLaunchArgument('algorithm', default_value='contour'),
        DeclareLaunchArgument('mission_timeout', default_value='60.0'),
        DeclareLaunchArgument('sensor_timeout', default_value='0.5'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('start_delay', default_value='0.0'),
        Node(
            package='san_de9_autonom',
            executable='robot_simulator',
            output='screen',
            parameters=[{'world': LaunchConfiguration('world')}],
        ),
        TimerAction(period=LaunchConfiguration('start_delay'), actions=[Node(
            package='san_de9_autonom',
            executable='waypoint_controller',
            output='screen',
            parameters=[
                {'goal_x': ParameterValue(goal_x, value_type=float),
                 'goal_y': ParameterValue(goal_y, value_type=float),
                 'waypoints': ParameterValue(waypoints, value_type=str),
                 'avoidance': ParameterValue(LaunchConfiguration('avoidance'), value_type=bool),
                 'algorithm': LaunchConfiguration('algorithm'),
                 'mission_timeout': ParameterValue(LaunchConfiguration('mission_timeout'), value_type=float),
                 'sensor_timeout': ParameterValue(LaunchConfiguration('sensor_timeout'), value_type=float)},
            ],
        )]),
        Node(package='rviz2', executable='rviz2', output='screen',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', PathJoinSubstitution([
                 FindPackageShare('san_de9_autonom'), 'rviz', 'navigation.rviz'])]),
    ])
