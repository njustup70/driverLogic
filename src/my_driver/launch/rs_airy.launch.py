from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
import os


def generate_launch_description():
    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument(
        'use_rviz', default_value='true', description='Start rviz if use is True'))
    # 新版 rslidar_sdk 的安装前缀；默认使用工控机本地新编的那一套。
    # 不要用 get_package_share_directory('rslidar_sdk')，它会被旧 install 抢占。
    ld.add_action(DeclareLaunchArgument(
        'rslidar_prefix', default_value='/home/up70/driverLogic/install',
        description='Prefix of the new rslidar_sdk install (contains lib/ and share/)'))

    my_pacakge_path = get_package_share_directory('my_driver')
    rslidar_prefix = LaunchConfiguration('rslidar_prefix')
    rviz_config = PathJoinSubstitution([
        rslidar_prefix, 'share', 'rslidar_sdk', 'rviz', 'rviz2.rviz'])

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        condition=IfCondition(LaunchConfiguration('use_rviz'))
    )

    config_file = os.path.join(my_pacakge_path, 'config', 'rs_airy.yaml')
    rslidar_sdk_node = Node(
        package='rslidar_sdk',
        # 绝对路径强制指向新编的 XYZIRT 版本，避免 AMENT_PREFIX_PATH 命中旧版。
        executable=PathJoinSubstitution([
            rslidar_prefix, 'rslidar_sdk', 'lib', 'rslidar_sdk', 'rslidar_sdk_node']),
        name='rslidar_sdk_node',
        output='screen',
        parameters=[{'config_path': config_file}],
        namespace='rslidar_sdk'
    )
    official_imu_to_lidar = Node(
        package='perception',
        executable='official_to_lidar.py',
        name='official_imu_to_lidar'
    )
    ld.add_action(rslidar_sdk_node)
    ld.add_action(rviz_node)
    ld.add_action(official_imu_to_lidar)
    return ld
