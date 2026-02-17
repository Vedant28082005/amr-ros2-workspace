import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # 1. Locate the Navigation 2 Bringup Package
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    
    # 2. Define the path to YOUR saved map
    map_file = os.path.expanduser('~/ros2_ws/my_lab_map.yaml')
    
    # 3. Define the path to YOUR CUSTOM PARAMETERS (The Fix!)
    # We now point to the file inside your robot_controller package
    pkg_dir = get_package_share_directory('robot_controller')
    params_file = os.path.join(pkg_dir, 'config', 'my_nav2_params.yaml')

    # 4. Include the Official Nav2 Launch File
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_file,
            'use_sim_time': 'false', 
            'params_file': params_file, # <--- Using your custom file
            'autostart': 'true',     
        }.items()
    )

    return LaunchDescription([
        nav2_launch
    ])