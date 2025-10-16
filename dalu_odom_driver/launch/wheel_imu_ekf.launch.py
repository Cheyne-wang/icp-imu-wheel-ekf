import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    # 使用 get_package_share_directory 动态获取包路径
    config_file = os.path.join(
        get_package_share_directory("dalu_odom_driver"), "config", "wheel_imu_ekf.yaml"
    )
    odom_topic_arg = DeclareLaunchArgument(
        "odom_topic",
        default_value="odom",
        description="Remap target for 'odometry/filtered' → <odom_topic>",
    )

    wheel_odom_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("dalu_odom_driver"),
                "launch",
                "dalu_odom_test.launch.py",
            )
        )
    )

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        output="screen",
        parameters=[
            LaunchConfiguration("ekf_config_file")
        ],  # 使用 LaunchConfiguration 来传递路径
        remappings=[("odometry/filtered", LaunchConfiguration("odom_topic"))],
    )
    return LaunchDescription(
        [
            # 声明配置文件路径作为启动参数
            DeclareLaunchArgument(
                "ekf_config_file",
                default_value=config_file,
                description="Path to the EKF configuration file",
            ),
            odom_topic_arg,
            wheel_odom_launch,
            ekf_node,
        ]
    )
