#!/usr/bin/env python3
"""Publish JointTrajectory messages to /arm_controller/joint_trajectory.

Cycles through a list of demo poses, one pose every `period` seconds.
Each message has one point the arm must reach within `move_time` seconds.

Run:
    ros2 run arm_control trajectory_publisher
    ros2 run arm_control trajectory_publisher --ros-args -p period:=4.0 -p move_time:=2.0
"""
import math

import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4']  # must match the URDF exactly
LIMIT = math.pi / 2  # every joint: -90 .. +90 deg (servo 0..180)

# Demo poses [joint1, joint2, joint3, joint4] in radians
POSES = [
    [0.0, 0.0, 0.0, 0.0],      # straight up (home)
    [1.0, 0.5, 0.6, 0.3],      # reach to one side
    [-1.0, -0.4, 0.8, -0.5],   # reach to the other side
    [0.5, 0.9, -0.7, 0.6],     # fold
]


class TrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('trajectory_publisher')

        self.declare_parameter('period', 3.0)      # seconds between commands
        self.declare_parameter('move_time', 2.0)   # time_from_start of each point

        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.index = 0
        period = self.get_parameter('period').value
        self.timer = self.create_timer(period, self.publish_next)
        self.get_logger().info(f'Publishing {len(POSES)} poses, one every {period:.1f} s')

    def publish_next(self):
        positions = [max(-LIMIT, min(LIMIT, p)) for p in POSES[self.index]]
        move_time = self.get_parameter('move_time').value

        point = JointTrajectoryPoint()
        point.positions = positions
        # velocities / accelerations / effort left empty (servos only take positions)
        point.time_from_start = Duration(sec=int(move_time),
                                         nanosec=int((move_time % 1.0) * 1e9))

        msg = JointTrajectory()
        msg.joint_names = JOINT_NAMES
        msg.points = [point]
        self.pub.publish(msg)

        self.get_logger().info(
            f'Pose {self.index}: ' + ', '.join(f'{n}={p:+.2f}' for n, p in zip(JOINT_NAMES, positions)))
        self.index = (self.index + 1) % len(POSES)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
