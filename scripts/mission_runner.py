#!/usr/bin/env python3
"""Warehouse mission layer: drives pick -> drop cycles through Nav2.

Locations and the task list come from config/missions.yaml (map-frame poses).
Needs Nav2 running on a map whose origin matches the world (spawn at 0,0,0),
e.g. navigation.launch.py slam:=false with maps/warehouse.yaml.
"""

import math
import sys

import rclpy
import yaml
from rclpy.utilities import remove_ros_args
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def make_pose(navigator, x, y, yaw_deg):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    yaw = math.radians(yaw_deg)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def main():
    rclpy.init()
    argv = remove_ros_args(sys.argv)
    path = (argv[1] if len(argv) > 1 else
            get_package_share_directory('diffbot_example') + '/config/missions.yaml')
    with open(path) as f:
        cfg = yaml.safe_load(f)
    locations = cfg['locations']
    cycles = int(cfg.get('cycles', 1))

    navigator = BasicNavigator()
    start = cfg.get('initial_pose')
    if start:
        navigator.setInitialPose(make_pose(navigator, start['x'], start['y'], start.get('yaw_deg', 0.0)))
    navigator.waitUntilNav2Active()

    for cycle in range(1, cycles + 1):
        for step in cfg['tasks']:
            loc = locations[step['go_to']]
            navigator.get_logger().info(
                f"[cycle {cycle}/{cycles}] -> {step['go_to']} ({step.get('action', 'visit')})")
            navigator.goToPose(make_pose(navigator, loc['x'], loc['y'], loc.get('yaw_deg', 0.0)))
            while not navigator.isTaskComplete():
                rclpy.spin_once(navigator, timeout_sec=0.2)
            result = navigator.getResult()
            if result != TaskResult.SUCCEEDED:
                navigator.get_logger().error(f"Mission aborted at {step['go_to']}: {result}")
                rclpy.shutdown()
                return 1
            navigator.get_logger().info(f"Reached {step['go_to']}")
    navigator.get_logger().info('Mission complete')
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
