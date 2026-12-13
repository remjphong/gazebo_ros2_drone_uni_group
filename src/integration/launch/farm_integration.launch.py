import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mission_id = LaunchConfiguration("mission_id", default="approach-01")
    nav_mode = LaunchConfiguration("nav_mode", default="approach")
    camera_topic = LaunchConfiguration("camera_topic", default="/farm_5ha/reference/image")
    verify_after_spray = LaunchConfiguration("verify_after_spray", default="false")
    multi_target_demo = LaunchConfiguration("multi_target_demo", default="false")

    decision_cfg = os.path.join(get_package_share_directory("decision_module"), "config", "decision_params.yaml")
    nav_cfg = os.path.join(get_package_share_directory("navigation_module"), "config", "navigation_config.yaml")
    perc_cfg = os.path.join(get_package_share_directory("perception_module"), "config", "perception_config.yaml")

    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="farm_gz_bridge",
        arguments=[
            "/farm_5ha/reference/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/world/farm_5ha_project/model/x500_lidar_cam_0/link/camera_link/sensor/camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/world/farm_5ha_project/model/x500_lidar_cam_0/link/link/sensor/lidar_2d_v2/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
        ],
        output="screen",
    )

    decision_node = Node(
        package="decision_module",
        executable="decision_node",
        name="decision_node",
        parameters=[decision_cfg, {"mission_id": mission_id, "verify_after_spray": verify_after_spray}],
        output="screen",
    )

    navigation_node = Node(
        package="navigation_module",
        executable="navigation_node",
        name="navigation_node",
        parameters=[nav_cfg, {"mission_id": mission_id, "default_mode": nav_mode}],
        output="screen",
    )

    perception_node = Node(
        package="perception_module",
        executable="perception_node",
        name="perception_node",
        parameters=[perc_cfg, {"mission_id": mission_id, "camera_topic": camera_topic, "multi_target_demo": multi_target_demo}],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("mission_id", default_value="approach-01"),
        DeclareLaunchArgument("nav_mode", default_value="approach"),
        DeclareLaunchArgument("camera_topic", default_value="/farm_5ha/reference/image"),
        DeclareLaunchArgument("verify_after_spray", default_value="false"),
        DeclareLaunchArgument("multi_target_demo", default_value="false"),
        gz_bridge,
        decision_node,
        navigation_node,
        perception_node,
    ])
