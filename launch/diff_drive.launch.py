import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 获取参数文件路径
    config = os.path.join(
        get_package_share_directory('diff_drive_controller'),
        'config',
        'robot_params.yaml'
    )

    # 差分驱动节点
    diff_drive_node = Node(
        package='diff_drive_controller',
        executable='diff_drive_node',
        name='diff_drive_node',
        output='screen',
        parameters=[config], # <-- 加载配置文件
        emulate_tty=True
    )

    return LaunchDescription([
        diff_drive_node,
    ])
