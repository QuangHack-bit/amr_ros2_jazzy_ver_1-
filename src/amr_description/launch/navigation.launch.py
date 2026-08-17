import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    pkg_amr = get_package_share_directory('amr_description')
    nav2_bringup_pkg = get_package_share_directory('nav2_bringup')
    
    # 1. NHẬN CÁC THAM SỐ TỪ BRINGUP_AMR.LAUNCH.PY TRUYỀN XUỐNG
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    
    # 2. Trỏ đến bản đồ
    map_file = os.path.join(pkg_amr, 'maps', 'office_map.yaml')

    # 3. Khởi chạy hệ sinh thái Nav2
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_pkg, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': map_file,
            'use_sim_time': use_sim_time,   # <--- Đã đồng bộ
            'params_file': params_file ,     # <--- Đã đồng bộ
            'use_composition': 'False',  # <--- BẮT BUỘC THÊM: Ngăn chặn triệt để lỗi sập container
            'autostart': 'True'
        }.items()
    )

    return LaunchDescription([
        # Khai báo để hệ thống hiểu các biến này
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(pkg_amr, 'config', 'nav2_params.yaml')),
        nav2_launch
    ])