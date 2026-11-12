"""Run a physical RealSense, SMART MoveIt/RViz, and the cloud filter."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    image_topic = LaunchConfiguration("image_topic")
    point_cloud_topic = LaunchConfiguration("point_cloud_topic")
    camera_parent_frame = LaunchConfiguration("camera_parent_frame")
    camera_frame = LaunchConfiguration("camera_frame")
    publish_camera_mount_tf = LaunchConfiguration("publish_camera_mount_tf")

    realsense_share = get_package_share_directory("realsense2_camera")
    moveit_share = get_package_share_directory("smart_moveit_config")

    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [realsense_share, "/launch/rs_launch.py"]
        ),
        launch_arguments={
            "pointcloud.enable": "true",
            "pointcloud.ordered_pc": "true",
            "align_depth.enable": "true",
            "enable_color": "true",
            "enable_depth": "true",
        }.items(),
    )

    moveit_demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [moveit_share, "/launch/demo.launch.py"]
        )
    )

    perception = Node(
        package="smart_perception",
        executable="table_octomap",
        name="table_octomap",
        output="screen",
        parameters=[{
            "use_sim_time": False,
            "point_cloud_topic": point_cloud_topic,
            "output_topic": "/smart/desk/points",
        }],
    )

    camera_mount_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="d435i_camera_mount_tf",
        output="screen",
        condition=IfCondition(publish_camera_mount_tf),
        arguments=[
            "--x", LaunchConfiguration("camera_x"),
            "--y", LaunchConfiguration("camera_y"),
            "--z", LaunchConfiguration("camera_z"),
            "--roll", LaunchConfiguration("camera_roll"),
            "--pitch", LaunchConfiguration("camera_pitch"),
            "--yaw", LaunchConfiguration("camera_yaw"),
            "--frame-id", camera_parent_frame,
            "--child-frame-id", camera_frame,
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "image_topic", default_value="/camera/camera/color/image_raw"
            ),
            DeclareLaunchArgument(
                "point_cloud_topic",
                default_value="/camera/camera/depth/color/points",
            ),
            DeclareLaunchArgument("camera_parent_frame", default_value="D435i_link"),
            DeclareLaunchArgument("camera_frame", default_value="camera_link"),
            DeclareLaunchArgument("publish_camera_mount_tf", default_value="true"),
            DeclareLaunchArgument("camera_x", default_value="0.0"),
            DeclareLaunchArgument("camera_y", default_value="0.0"),
            DeclareLaunchArgument("camera_z", default_value="0.0"),
            DeclareLaunchArgument("camera_roll", default_value="0.0"),
            DeclareLaunchArgument("camera_pitch", default_value="0.0"),
            DeclareLaunchArgument("camera_yaw", default_value="0.0"),
            realsense,
            camera_mount_tf,
            moveit_demo,
            perception,
        ]
    )
