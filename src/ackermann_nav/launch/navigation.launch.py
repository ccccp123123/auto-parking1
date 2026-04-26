import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    my_nav_dir = get_package_share_directory('ackermann_nav')
    
    map_yaml_file = os.path.join(my_nav_dir, 'maps', 'parking_map.yaml')
    params_file = os.path.join(my_nav_dir, 'config', 'ackermann_nav2_params.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),

        # 【核心修复】：必须加回 3D 转 2D 节点！
        # 否则 AMCL 定位算法没有 /scan 数据，小车在地图上就是瞎的，无法定位！
        Node(
            package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            remappings=[
                ('cloud_in', '/velodyne_points'),
                ('scan', '/scan')
            ],
            parameters=[{
                'target_frame': 'base_footprint',
                'transform_tolerance': 0.01,
                'min_height': 0.15,
                'max_height': 0.50,
                'angle_min': -3.14159,
                'angle_max': 3.14159,
                'angle_increment': 0.0087,
                'scan_time': 0.1,
                'range_min': 0.2,
                'range_max': 20.0,
                'use_inf': True,
                'inf_epsilon': 1.0,
                'use_sim_time': use_sim_time
            }],
        ),

        # 启动 Nav2 (内部包含了 map_server 发布地图，以及 amcl 接收 /scan 进行定位)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'map': map_yaml_file,
                'params_file': params_file,
                'use_sim_time': use_sim_time
            }.items(),
        )
    ])