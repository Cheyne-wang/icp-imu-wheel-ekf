import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import (
    get_package_share_directory,
    PackageNotFoundError,
)

from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource


def launch_setup(context, *args, **kwargs):
    actions = []

    # 获取 Launch 参数
    bag_path = LaunchConfiguration("bag_filename").perform(context).strip()

    # ==== 加载参数文件 ====
    try:
        param_path = (
            Path(get_package_share_directory("dalu_odom_driver"))
            / "config"
            / "params.yaml"
        )
    except PackageNotFoundError:
        print("❌ [Launch] dalu_robot 包未找到，无法加载参数文件")
        return []

    if not param_path.is_file():
        print(f"⚠️ [Launch] 参数文件不存在: {param_path}")
        return []

    print(f"✅ [Launch] 参数文件路径: {param_path}")

    # ==== 启动 dalu_odom_node ====
    actions.append(
        Node(
            package="dalu_odom_driver",
            executable="dalu_odom_node",
            name="dl_odometry_node",
            parameters=[param_path],
            output="screen",
        )
    )

    print("✅ [Launch] 启动 dalu_odom_node")

    # ==== 加载 URDF ====
    try:
        urdf_path = (
            Path(get_package_share_directory("dalu_robot")) / "urdf" / "mini_andi.urdf"
        )
        if urdf_path.is_file():
            with open(urdf_path, "r") as inf:
                robot_desc = inf.read()
            print(f"✅ [Launch] 成功加载 URDF: {urdf_path}")
            actions.append(
                Node(
                    package="robot_state_publisher",
                    executable="robot_state_publisher",
                    name="robot_state_publisher",
                    parameters=[param_path,
                    {"robot_description": robot_desc},
                    {"pub_tf": True},
                    ],
                    output="screen",
                    
                )
            )
        else:
            print(f"⚠️ [Launch] URDF 文件不存在: {urdf_path}")
    except PackageNotFoundError:
        print("❌ [Launch] dalu_robot 包未找到，无法加载 URDF")

    # ==== Include wheel_odom.launch.py ====
    try:
        include_path = (
            Path(get_package_share_directory("dalu_robot"))
            / "launch"
            / "include"
            / "wheel_odom.launch.py"
        )
        if include_path.is_file():
            print(f"✅ [Launch] 加载 wheel_odom.launch.py: {include_path}")
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(str(include_path))
                )
            )
        else:
            print(f"⚠️ [Launch] wheel_odom.launch.py 不存在: {include_path}")
    except PackageNotFoundError:
        print("❌ [Launch] dalu_robot 包未找到，无法加载 wheel_odom.launch.py")

    # ==== 播放 rosbag ====
    if bag_path and os.path.exists(bag_path):
        print(f"📦 [Launch] 播放 bag: {bag_path}")
        actions.append(
            ExecuteProcess(
                cmd=["ros2", "bag", "play", "--clock", "-k", bag_path], output="screen"
            )
        )
    else:
        print(f"⚠️ [Launch] 指定的 bag 文件不存在: {bag_path}")

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "bag_filename",
                default_value="/home/cat/2025-03-27-10-29-20.bag",
                description="Path to ROS 2 bag file",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
