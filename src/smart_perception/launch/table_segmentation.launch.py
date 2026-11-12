from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    model = LaunchConfiguration("model")
    confidence = LaunchConfiguration("confidence")
    device = LaunchConfiguration("device")
    filter_mode = LaunchConfiguration("filter_mode")
    minimum_shape_area = LaunchConfiguration("minimum_shape_area")
    maximum_shape_area_ratio = LaunchConfiguration("maximum_shape_area_ratio")
    square_aspect_tolerance = LaunchConfiguration("square_aspect_tolerance")
    maximum_circularity = LaunchConfiguration("maximum_circularity")
    minimum_saturation = LaunchConfiguration("minimum_saturation")
    image_topic = LaunchConfiguration("image_topic")
    point_cloud_topic = LaunchConfiguration("point_cloud_topic")
    output_point_cloud_topic = LaunchConfiguration("output_point_cloud_topic")
    use_sim_time = LaunchConfiguration("use_sim_time")

    table_filter = Node(
        package="smart_perception",
        executable="table_cloud_filter",
        name="table_cloud_filter",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "model": model,
                "confidence": confidence,
                "device": device,
                "filter_mode": filter_mode,
                "minimum_shape_area": minimum_shape_area,
                "maximum_shape_area_ratio": maximum_shape_area_ratio,
                "square_aspect_tolerance": square_aspect_tolerance,
                "maximum_circularity": maximum_circularity,
                "minimum_saturation": minimum_saturation,
            }
        ],
        remappings=[
            ("/smart/d435i/image", image_topic),
            ("/smart/d435i/depth/points", point_cloud_topic),
            ("/smart/desk/points", output_point_cloud_topic),
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("model", default_value="yolo11n-seg.pt"),
            DeclareLaunchArgument("confidence", default_value="0.35"),
            DeclareLaunchArgument("device", default_value=""),
            DeclareLaunchArgument("filter_mode", default_value="quadrilateral"),
            DeclareLaunchArgument("minimum_shape_area", default_value="400.0"),
            DeclareLaunchArgument("maximum_shape_area_ratio", default_value="0.70"),
            DeclareLaunchArgument("square_aspect_tolerance", default_value="0.80"),
            DeclareLaunchArgument("maximum_circularity", default_value="0.82"),
            DeclareLaunchArgument("minimum_saturation", default_value="20"),
            DeclareLaunchArgument(
                "image_topic",
                default_value="/camera/camera/color/image_raw",
                description="Color image topic aligned with the point cloud",
            ),
            DeclareLaunchArgument(
                "point_cloud_topic",
                default_value="/camera/camera/depth/color/points",
                description="Organized RealSense PointCloud2 topic",
            ),
            DeclareLaunchArgument(
                "output_point_cloud_topic",
                default_value="/smart/desk/points",
                description="Filtered cloud consumed by MoveIt OctoMap",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            table_filter,
        ]
    )
