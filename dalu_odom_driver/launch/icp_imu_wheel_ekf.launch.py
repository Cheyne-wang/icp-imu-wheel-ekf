import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription, LaunchContext
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context: LaunchContext, *args, **kwargs):
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() in (
        "true",
        "1",
        "yes",
    )
    lidar_topic = LaunchConfiguration("lidar_topic").perform(context)
    imu_topic = LaunchConfiguration("imu_topic").perform(context)
    frame_id = LaunchConfiguration("frame_id").perform(context)
    fixed_frame_id = LaunchConfiguration("fixed_frame_id").perform(context)
    external_odom_frame_id = LaunchConfiguration("external_odom_frame_id").perform(
        context
    )
    expected_update_rate = float(
        LaunchConfiguration("expected_update_rate").perform(context)
    )
    deskewing_slerp = LaunchConfiguration("deskewing_slerp").perform(
        context
    ).lower() in ("true", "1", "yes")

    # 若未显式给出 fixed_frame_id，则优先用外部里程计坐标系，否则用 IMU 派生的 stabilized 坐标系
    fixed_frame_from_imu = False
    if not fixed_frame_id:
        if external_odom_frame_id:
            fixed_frame_id = external_odom_frame_id
        else:
            fixed_frame_from_imu = True
            fixed_frame_id = f"{frame_id}_stabilized"

    lidar_topic_deskewed = f"{lidar_topic}/deskewed"

    icp_params = {
        "frame_id": frame_id,
        "odom_frame_id": "icp_odom",
        "publish_tf": False,
        "expected_update_rate": expected_update_rate,
        "wait_for_transform": 0.2,
        "wait_imu_to_init": True,
        "always_check_imu_tf": False,
        "approx_sync": True,
        "approx_sync_max_interval": 0.04,
        "topic_queue_size": 30,
        "sync_queue_size": 30,
        "qos": 1,
        "qos_imu": 1,
        "guess_frame_id": fixed_frame_id,
        "guess_min_translation": 0.0,
        "guess_min_rotation": 0.0,
        "Icp/PointToPlane": "true",
        "Icp/Iterations": "10",
        "Icp/VoxelSize": "0.1",
        "Icp/Epsilon": "0.001",
        "Icp/PointToPlaneK": "20",
        "Icp/PointToPlaneRadius": "0",
        "Icp/MaxTranslation": "3",
        "Icp/MaxCorrespondenceDistance": "1.0",
        "Icp/Strategy": "1",
        "Icp/OutlierRatio": "0.7",
        "Odom/ScanKeyFrameThr": "0.4",
        "OdomF2M/ScanSubtractRadius": "0.1",
        "OdomF2M/ScanMaxSize": "15000",
        "OdomF2M/BundleAdjustment": "false",
        "Icp/CorrespondenceRatio": "0.03",
        "subscribe_scan": False,
    }

    config_file = os.path.join(
        get_package_share_directory("dalu_odom_driver"),
        "config",
        "icp_wheel_imu_ekf.yaml",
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
            config_file,
        ],
        remappings=[("odometry/filtered", "odom")],
    )

    actions = [wheel_odom_launch]

    # 只有当用 IMU 推导 fixed_frame 时，才需要 imu_to_tf
    if fixed_frame_from_imu:
        actions.append(
            Node(
                package="rtabmap_util",
                executable="imu_to_tf",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "fixed_frame_id": fixed_frame_id,
                        "base_frame_id": frame_id,
                        "wait_for_transform_duration": 0.001,
                    }
                ],
                remappings=[("imu/data", imu_topic)],
            )
        )

    # Lidar 去畸变（deskew）
    # rtabmap_util 的 lidar_deskewing 默认会在输入话题后缀加 "/deskewed" 输出
    actions.append(
        Node(
            package="rtabmap_util",
            executable="lidar_deskewing",
            output="screen",
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "fixed_frame_id": "imu_link",
                    "wait_for_transform": 0.6,
                    "slerp": deskewing_slerp,
                }
            ],
            remappings=[("input_cloud", lidar_topic)],
        )
    )

    actions.append(
        Node(
            package="rtabmap_odom",
            executable="icp_odometry",
            output="screen",
            parameters=[icp_params],
            remappings=[
                ("scan_cloud", lidar_topic_deskewed),
                ("imu", imu_topic),
                ("odom", "icp_odom"),
                ("scan", "/scanf"),
            ],
            arguments=["--ros-args", "--log-level", "WARN"],
        )
    )

    actions.append(ekf_node)

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument(
                "deskewing_slerp",
                default_value="true",
                description=(
                    "Use fast slerp interpolation between first and last stamps of the scan for deskewing. "
                    "Faster but slightly less accurate than per-point TF."
                ),
            ),
            DeclareLaunchArgument(
                "lidar_topic",
                default_value="/points",
                description="Lidar PointCloud2 topic.",
            ),
            DeclareLaunchArgument(
                "frame_id",
                default_value="base_link",
                description="Base frame of the robot.",
            ),
            DeclareLaunchArgument(
                "imu_topic", default_value="/imu", description="IMU topic."
            ),
            DeclareLaunchArgument(
                "expected_update_rate",
                default_value="40.0",
                description="Expected lidar frame rate (Hz).",
            ),
            # 让 fixed_frame_id 默认为空，这样可以按描述自动推导
            DeclareLaunchArgument(
                "fixed_frame_id",
                default_value="odom",
                description="Fixed frame used for lidar deskewing. If empty, use external_odom_frame_id; "
                "if that is also empty, use '<frame_id>_stabilized'.",
            ),
            DeclareLaunchArgument(
                "external_odom_frame_id",
                default_value="",
                description="If provided, use this as the fixed/world frame (e.g., 'map' or 'odom').",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
