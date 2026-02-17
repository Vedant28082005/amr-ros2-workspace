from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():

    rviz_config = PathJoinSubstitution([
        FindPackageShare("robot_base"),
        "rviz",
        "robot_view.rviz"
    ])

    return LaunchDescription([

        # Robot Base Node
        Node(
            package='robot_base',
            executable='robot_base',
            name='robot_base',
            output='screen'
        ),

        # Joy Node
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen'
        ),

        # Teleop Node
        Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name='teleop_twist_joy_node',
            parameters=[{
                'axis_linear.x': 1,
                'axis_angular.yaw': 0,
                'scale_linear.x': 0.45,
                'scale_angular.yaw': 1.0,
                'require_enable_button': False
            }],
            output='screen'
        ),

        # RViz
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen'
        ),
    ])
