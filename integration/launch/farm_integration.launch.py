import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    mission_id = LaunchConfiguration('mission_id', default='coverage-01')

    # Đường dẫn cấu hình của Module A
    decision_module_dir = get_package_share_directory('decision_module')
    decision_config = os.path.join(decision_module_dir, 'config', 'decision_params.yaml')

    # Node A: Decision Module
    decision_node = Node(
        package='decision_module',
        executable='decision_node',
        name='decision_node',
        parameters=[decision_config, {'use_sim_time': use_sim_time}],
        output='screen'
    )

    # Ghi chú cho A: Khi tích hợp với B, C, D, bạn sẽ thêm các Node hoặc IncludeLaunchDescription 
    # của B (flight_adapter), C (navigation_node), D (perception_node) vào danh sách bên dưới.
    # Hiện tại, file launch này đang chạy riêng Module A để đảm bảo build xanh.

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation clock'),
        DeclareLaunchArgument('mission_id', default_value='coverage-01', description='Mission ID for the current run'),
        decision_node,
    ])
