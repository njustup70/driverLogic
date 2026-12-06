#!/usr/bin/env python3
"""R2n 单车集中启动入口。

这个文件运行在主逻辑容器内，负责：

1. 启动本容器内的传感器 launch（当前为 ``my_driver/rs_airy.launch.py``）；
2. 启动主逻辑或测试入口（``R2n_Main`` / ``rgbd_test``）；
3. 可选启动 Foxglove、rosbag；
4. 通过 Docker socket 触发已创建的兄弟容器：
   ``zenoh_runtime``、``vision_runtime``、``voxel_slam_ros2_runtime``。

跨容器边界
    视觉、SLAM、Zenoh 是独立容器，不能在主容器里用 IncludeLaunchDescription
    直接启动；这里只对已存在的容器执行 ``docker start``，容器创建仍由
    ``docker/R2n_compose.yml`` 负责。

示例
-----
普通主逻辑::

    ros2 launch rc_bringup R2n.launch.py

视觉只读测试::

    ros2 launch rc_bringup R2n.launch.py \
        main_module:=rgbd_test \
        start_sensors:=false \
        start_sidecars:=false \
        start_foxglove:=false \
        start_rosbag:=false

只启动主容器内节点、不碰其他容器::

    ros2 launch rc_bringup R2n.launch.py start_sidecars:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 容器里仓库根是 ~/ros2_ws；直接从源码目录 launch 时用 launch/../.. 回退。
    ws_src = os.path.expanduser("~/ros2_ws/src")
    source_src = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    src_path = ws_src if os.path.isdir(os.path.join(ws_src, "MainLogic")) else source_src

    main_module = LaunchConfiguration("main_module")
    main_func = LaunchConfiguration("main_func")
    start_sensors = LaunchConfiguration("start_sensors")
    start_sidecars = LaunchConfiguration("start_sidecars")
    start_hik = LaunchConfiguration("start_hik")
    start_foxglove = LaunchConfiguration("start_foxglove")
    start_rosbag = LaunchConfiguration("start_rosbag")
    use_rviz = LaunchConfiguration("use_rviz")
    rslidar_prefix = LaunchConfiguration("rslidar_prefix")

    # 兄弟容器由 compose 创建；这里只负责启动，不负责构建/创建。
    # zenoh/vision 必须先于主逻辑启动；voxel 需要雷达数据开始后再启动，
    # 否则 Voxel SLAM 会停在初始化阶段，不发布 camera_init -> aft_mapped。
    sidecars = ExecuteProcess(
        cmd=[
            "docker",
            "start",
            "zenoh_runtime",
            "vision_runtime",
        ],
        output="screen",
        condition=IfCondition(start_sidecars),
    )
    voxel_sidecar = ExecuteProcess(
        cmd=["docker", "restart", "voxel_slam_ros2_runtime"],
        output="screen",
        condition=IfCondition(start_sidecars),
    )
    voxel_delayed = TimerAction(period=5.0, actions=[voxel_sidecar])

    try:
        driver_share = get_package_share_directory("my_driver")
    except Exception:
        # 只跑主逻辑/视觉测试时，容器里可能没有 my_driver；不要因此挡住 launch。
        driver_share = None

    sensor_launch = None
    hik_launch = None
    if driver_share is not None:
        sensor_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(driver_share, "launch", "rs_airy.launch.py")
            ),
            launch_arguments={
                "use_rviz": use_rviz,
                "rslidar_prefix": rslidar_prefix,
            }.items(),
            condition=IfCondition(start_sensors),
        )

        # 当前视觉使用 Orbbec，默认不启动 Hik；需要旧 Hik 链路时显式打开。
        hik_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(driver_share, "launch", "hik_camera.launch.py")
            ),
            condition=IfCondition(start_hik),
        )

    main_process = ExecuteProcess(
        cmd=[
            "python3",
            "-m",
            "MainLogic.Main",
            "--main-module",
            main_module,
            "--main-func",
            main_func,
        ],
        additional_env={
            "PYTHONPATH": f"{src_path}:" + os.environ.get("PYTHONPATH", ""),
            "PYTHONUNBUFFERED": "1",
        },
        output="screen",
        emulate_tty=True,
    )

    # 给 sidecar 一点启动时间；主逻辑晚 3 秒启动。
    main_delayed = TimerAction(period=3.0, actions=[main_process])

    foxglove = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="foxglove_bridge",
        emulate_tty=False,
        arguments=["--ros-args", "--log-level", "FATAL"],
        condition=IfCondition(start_foxglove),
    )

    rosbag = Node(
        package="python_pkg",
        executable="rosbag_record",
        name="rosbag_record",
        output="screen",
        emulate_tty=True,
        parameters=[
            {"topic_blacklist": ["*/compressed*", "/livox/lidar", "livox/imu"]}
        ],
        condition=IfCondition(start_rosbag),
    )
    rosbag_delayed = TimerAction(period=5.0, actions=[rosbag])

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "main_module",
                default_value="R2n_Main",
                description="MainLogic.MAIN 下的入口模块；视觉测试用 rgbd_test",
            ),
            DeclareLaunchArgument(
                "main_func",
                default_value="async_main",
                description="入口模块中的异步函数名",
            ),
            DeclareLaunchArgument(
                "start_sensors",
                default_value="true",
                description="是否启动 my_driver/rs_airy.launch.py",
            ),
            DeclareLaunchArgument(
                "start_sidecars",
                default_value="true",
                description="是否 docker start zenoh/vision；voxel 延迟启动",
            ),
            DeclareLaunchArgument(
                "start_hik",
                default_value="false",
                description="是否启动旧 Hik 相机链路；Orbbec 视觉下保持 false",
            ),
            DeclareLaunchArgument(
                "start_foxglove",
                default_value="false",
                description="是否启动 foxglove_bridge",
            ),
            DeclareLaunchArgument(
                "start_rosbag",
                default_value="false",
                description="是否启动 rosbag_record",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="false",
                description="传感器 launch 是否启用 RViz",
            ),
            DeclareLaunchArgument(
                "rslidar_prefix",
                default_value=os.path.expanduser("~/ros2_ws/install"),
                description="rslidar_sdk 安装前缀，需包含 lib/ 和 share/",
            ),
            sidecars,
            *(
                [sensor_launch, hik_launch]
                if sensor_launch is not None
                else [LogInfo(msg="[R2n] my_driver not installed; sensors skipped")]
            ),
            foxglove,
            voxel_delayed,
            main_delayed,
            rosbag_delayed,
        ]
    )
