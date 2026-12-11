"""姿勢推定ノードを起動する（カメラ・深度補完は lingbot_depth_ros2，セグメントは fragment_merge_seg_ros2 で別に起動する）．

    ros2 launch pose_estimation_ros2 pose.launch.py masknet_dir:=/path/to/MaskSVD
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [DeclareLaunchArgument("masknet_dir", default_value=""),
            DeclareLaunchArgument("enable_ball", default_value="true")]
    pose = Node(package="pose_estimation_ros2", executable="pose_node", output="screen",
                parameters=[{"masknet_dir": LaunchConfiguration("masknet_dir"),
                             "enable_ball": LaunchConfiguration("enable_ball")}])
    return LaunchDescription(args + [pose])
