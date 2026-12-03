"""SLAM + Nav2 for the diffbot warehouse sim. Start diffbot_gazebo_sim.launch.py first.

  slam:=true  (default)  slam_toolbox builds the map live; Nav2 navigates on it.
  slam:=false map:=...   Nav2 localizes (AMCL) on a saved map instead.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("diffbot_example")
    nav2 = FindPackageShare("nav2_bringup")

    slam = LaunchConfiguration("slam")
    map_yaml = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")
    rviz = LaunchConfiguration("rviz")

    args = [
        DeclareLaunchArgument("slam", default_value="true",
                              description="Build the map live with slam_toolbox."),
        DeclareLaunchArgument(
            "map",
            default_value=PathJoinSubstitution([pkg, "maps", "warehouse.yaml"]),
            description="Saved map (used when slam:=false).",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=PathJoinSubstitution([pkg, "config", "nav2_params.yaml"]),
        ),
        DeclareLaunchArgument("rviz", default_value="true",
                              description="Open the Nav2 RViz view."),
    ]

    slam_toolbox = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[PathJoinSubstitution([pkg, "config", "slam_toolbox.yaml"])],
        condition=IfCondition(slam),
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([nav2, "/launch/localization_launch.py"]),
        launch_arguments={
            "map": map_yaml,
            "use_sim_time": "true",
            "params_file": params_file,
            "autostart": "true",
        }.items(),
        condition=UnlessCondition(slam),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([nav2, "/launch/navigation_launch.py"]),
        launch_arguments={
            "use_sim_time": "true",
            "params_file": params_file,
            "autostart": "true",
        }.items(),
    )

    rviz_nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([nav2, "/launch/rviz_launch.py"]),
        condition=IfCondition(rviz),
    )

    return LaunchDescription(args + [slam_toolbox, localization, navigation, rviz_nav])
