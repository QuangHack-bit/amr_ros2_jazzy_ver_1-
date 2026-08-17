import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    pkg_amr_description = get_package_share_directory('amr_description')

   # pkg_slam_toolbox = get_package_share_directory('slam_toolbox')
    
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    # 1. Gọi file launch Gazebo (Môi trường + Robot State Publisher + Bridge)
    gazebo_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_amr_description, 'launch', 'amr.launch.py')
        )
    )

    # 2. Khởi chạy Node Virtual STM32
    stm32_node = Node(
        package='amr_description',
        executable='virtual_stm32_node',
        name='virtual_stm32_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # 3. Khởi chạy Node Động học thuận FK
    fk_node = Node(
        package='amr_description',
        executable='fk_node',
        name='fk_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'publish_tf': False}]
    )
    # Node Động học ngược
    ik_node = Node(
        package='amr_description',
        executable='ik_node',
        name='ik_node',
        output='screen'
    )

    # 4. Khởi chạy EKF Dung hợp IMU + Odom
    ekf_config_path = os.path.join(pkg_amr_description, 'config', 'ekf.yaml')
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config_path, {'use_sim_time': use_sim_time}]
    )

#     # 5. Khởi chạy SLAM Toolbox CHUẨN (Gọi file launch gốc + truyền ghi đè TF xe AMR)
#     slam_launch = IncludeLaunchDescription(
#         PythonLaunchDescriptionSource(
#             os.path.join(pkg_slam_toolbox, 'launch', 'online_async_launch.py')
#         ),
#         launch_arguments={
#            'use_sim_time': 'True',
#            'base_frame': 'base_footprint',
#             'odom_frame': 'odom',
#             'map_frame': 'map'
#         }.items()
#   )
    
    nav2_params_path = os.path.join(pkg_amr_description, 'config', 'nav2_params.yaml')
# --- BỔ SUNG: 5.5 KHỞI CHẠY HỆ THỐNG ĐIỀU HƯỚNG NAV2 ---
    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_amr_description, 'launch', 'navigation.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params_path  
        }.items()
    )

    # 6. Khởi chạy RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', 
            default_value='true', 
            description='Use simulation (Gazebo) clock if true'
        ),
        gazebo_sim_launch,
        stm32_node,
        fk_node,
        ik_node,
        ekf_node,
        #slam_launch,
        navigation_launch,
        rviz_node
    ])