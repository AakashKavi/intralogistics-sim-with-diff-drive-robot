"""Autonomous frontier exploration (explore_lite). Needs navigation.launch.py running with slam:=true."""
from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    explore = Node(
        package="explore_lite",
        executable="explore",
        name="explore_node",
        output="screen",
        parameters=[PathJoinSubstitution([FindPackageShare("diffbot_example"), "config", "explore.yaml"])],
    )
    return LaunchDescription([explore])
