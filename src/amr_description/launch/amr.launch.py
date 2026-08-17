import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
# ĐÃ BỔ SUNG THƯ VIỆN NÀY ĐỂ SỬA LỖI ROS 2 JAZZY YAML PARSER
from launch_ros.parameter_descriptions import ParameterValue 

def generate_launch_description():
    # 1. Tìm đường dẫn gốc của các gói
    pkg_amr = get_package_share_directory('amr_description')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    
    # 2. Xử lý file Xacro sang URDF
    xacro_file = os.path.join(pkg_amr, 'urdf', 'amr.urdf.xacro')
    world_file = os.path.join(pkg_amr, 'world', 'real_office.sdf')
    
    robot_description_config = Command(['xacro ', xacro_file])
    
    # ĐÃ SỬA: Bọc robot_description trong ParameterValue(..., value_type=str)
    params = {
        'robot_description': ParameterValue(robot_description_config, value_type=str), 
        'use_sim_time': True
    }

    # Node Robot State Publisher
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[params]
    )

    # 3. Khởi chạy Gazebo Harmonic chuẩn ROS 2 Jazzy
    gazebo_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': ['-r -v 4 ', world_file]}.items(),
    )

    # 4. Thả xe vào đúng World 'corporate_office_world'
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'amr_robot',
            '-world', 'corporate_office_world',
            '-x', '-7.0',
            '-y', '-6.0',
            '-z', '0.1'
        ],
        output='screen'
    )

    # 5. Cầu nối Bridge ROS 2 - Gazebo (Đã gỡ bỏ TF và Odom để nhường cho EKF)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
            '/imu/data@sensor_msgs/msg/Imu@gz.msgs.IMU',
            '/joint_states@sensor_msgs/msg/JointState@gz.msgs.Model'
        ],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    return LaunchDescription([
        node_robot_state_publisher,
        gazebo_sim,
        spawn_entity,
        bridge
    ])