import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mission_id = LaunchConfiguration("mission_id", default="approach-1ha-01")
    nav_mode = LaunchConfiguration("nav_mode", default="approach")

    farm_cfg_dir = Path.home() / "drone-sim/simulation/farm_1ha_project/config"
    dashboard_script = str(Path.home() / "drone-sim/drone-farm/scripts/drone_dashboard.py")
    decision_cfg = os.path.join(get_package_share_directory("decision_module"), "config", "decision_params.yaml")
    nav_cfg = os.path.join(get_package_share_directory("navigation_module"), "config", "navigation_config.yaml")
    perc_cfg = os.path.join(get_package_share_directory("perception_module"), "config", "perception_config.yaml")

    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="farm_1ha_gz_bridge",
        arguments=[
            "/x500_farm_agri/d435i/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/x500_farm_agri/d435i/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/x500_farm_agri/d435i/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            "/world/farm_1ha_project/model/x500_farm_agri_0/link/link/sensor/lidar_2d_v2/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
        ],
        remappings=[
            ("/world/farm_1ha_project/model/x500_farm_agri_0/link/link/sensor/lidar_2d_v2/scan", "/scan"),
        ],
        output="screen",
    )

    decision_node = Node(
        package="decision_module",
        executable="decision_node",
        name="decision_node",
        parameters=[
            decision_cfg,
            {
                "mission_id": mission_id,
                "decision_rate_hz": 5.0,
                "spray_arrive_radius_m": 3.5,
                "spray_altitude_m": 2.6,
            },
        ],
        output="screen",
    )

    navigation_node = Node(
        package="navigation_module",
        executable="navigation_node",
        name="navigation_node",
        parameters=[
            nav_cfg,
            {
                "mission_id": mission_id,
                "default_mode": nav_mode,
                "scenarios_json": str(farm_cfg_dir / "scenarios.json"),
                "collision_csv": str(farm_cfg_dir / "collision_geometry.csv"),
                "publish_rate_hz": 5.0,
                "cruise_altitude_agl_m": 5.0,
                "spray_altitude_agl_m": 2.6,
                "waypoint_reach_radius_m": 1.8,
                "safety_margin_m": 1.8,
                "lidar_safety_margin_m": 2.6,
                "lidar_mount_z_m": 0.26,
                "lidar_min_range_m": 0.55,
                "lidar_max_range_m": 14.0,
                "lidar_min_ground_z_m": 1.35,
                "lidar_max_tilt_deg": 15.0,
                "lidar_max_yaw_rate_dps": 45.0,
                "lidar_caution_dist_m": 4.5,
                "lidar_brake_dist_m": 2.0,
                "lidar_evade_dist_m": 1.3,
            },
        ],
        output="screen",
    )

    perception_node = Node(
        package="perception_module",
        executable="perception_node",
        name="perception_node",
        parameters=[
            perc_cfg,
            {
                "mission_id": mission_id,
                "camera_topic": "/x500_farm_agri/d435i/image",
                "depth_topic": "/x500_farm_agri/d435i/depth_image",
                "camera_info_topic": "/x500_farm_agri/d435i/camera_info",
                "ground_truth_csv": "",
                "fallback_hfov_rad": 1.21,
                "cluster_radius_m": 6.5,
                "min_confirm_frames": 2,
                "default_camera_world_xyz": [56.0, -40.0, 5.0],
            },
        ],
        output="screen",
    )

    dashboard_proc = ExecuteProcess(
        cmd=["python3", dashboard_script],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("mission_id", default_value="approach-1ha-01"),
        DeclareLaunchArgument("nav_mode", default_value="approach"),
        gz_bridge,
        decision_node,
        navigation_node,
        perception_node,
        dashboard_proc,
    ])
