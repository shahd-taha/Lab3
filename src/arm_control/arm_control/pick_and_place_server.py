#!/usr/bin/env python3
"""Autonomous pick-and-place action server  (/pick_and_place).

 status 0  move to pick pose   (IK -> /arm_controller/joint_trajectory, FK from /joint_states)
 status 1  close gripper
 status 2  move to drop pose
 status 3  open gripper
 result    success = True

The gripper is joint5 inside the SAME trajectory message (a joint_trajectory_controller
needs every configured joint in every message), so the existing topic, Gazebo controller
and serial bridge keep working.
"""
import math
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_interfaces.action import PickAndPlace
from arm_control import kinematics as kin

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
GRIPPER_JOINT = 'joint5'
ALL_JOINTS = ARM_JOINTS + [GRIPPER_JOINT]


class PickAndPlaceServer(Node):
    def __init__(self):
        super().__init__('pick_and_place_server')
        self.declare_parameter('tolerance_mm', 10.0)      # arrival tolerance
        self.declare_parameter('gripper_open', 0.8)       # rad  (tune on the real gripper)
        self.declare_parameter('gripper_closed', 0.0)     # rad
        self.declare_parameter('gripper_tol', 0.05)       # rad
        self.declare_parameter('approach_pitch_deg', 180.0)   # 180 = gripper points down
        self.declare_parameter('max_joint_speed', 0.6)    # rad/s, sets the move duration
        self.declare_parameter('move_timeout', 20.0)      # s
        self.declare_parameter('feedback_rate', 10.0)     # Hz

        cb = ReentrantCallbackGroup()
        self.joint_pos = {}
        self.last_cmd = {j: 0.0 for j in ALL_JOINTS}
        self.create_subscription(JointState, '/joint_states', self._on_joint_states, 10,
                                 callback_group=cb)
        self.traj_pub = self.create_publisher(JointTrajectory,
                                              '/arm_controller/joint_trajectory', 10)
        self._server = ActionServer(
            self, PickAndPlace, 'pick_and_place',
            execute_callback=self.execute,
            goal_callback=self._on_goal,
            cancel_callback=lambda gh: CancelResponse.ACCEPT,
            callback_group=cb)
        self.get_logger().info('pick_and_place action server ready')

    # ------------------------------------------------------------ helpers
    def _p(self, name):
        return self.get_parameter(name).value

    def _on_joint_states(self, msg):
        for n, p in zip(msg.name, msg.position):
            self.joint_pos[n] = p

    def _on_goal(self, goal):
        return GoalResponse.ACCEPT

    def _arm_q(self):
        """Current arm joint angles from /joint_states, or None if not received yet."""
        try:
            return [self.joint_pos[j] for j in ARM_JOINTS]
        except KeyError:
            return None

    def _solve(self, pose):
        p = pose.position
        return kin.ik(p.x, p.y, p.z, pitch=math.radians(self._p('approach_pitch_deg')))

    def _distance_mm(self, target_xyz):
        q = self._arm_q()
        if q is None:
            return 0
        return int(round(1000.0 * math.dist(kin.fk(q), target_xyz)))

    def _send(self, q_arm, gripper, duration):
        msg = JointTrajectory()
        msg.joint_names = ALL_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q_arm] + [float(gripper)]
        pt.time_from_start = Duration(sec=int(duration),
                                      nanosec=int((duration % 1) * 1e9))
        msg.points = [pt]
        self.traj_pub.publish(msg)
        for j, v in zip(ALL_JOINTS, pt.positions):
            self.last_cmd[j] = v

    def _duration_for(self, q_target):
        q = self._arm_q()
        if q is None:
            return 3.0
        return max(1.5, max(abs(a - b) for a, b in zip(q, q_target)) / self._p('max_joint_speed'))

    @staticmethod
    def _fb(status, dist):
        fb = PickAndPlace.Feedback()
        fb.status = status
        fb.distance = int(dist)
        return fb

    # ------------------------------------------------------------ phases
    def _move(self, gh, q_target, xyz, status):
        """Status 0 / 2: command the arm, stream feedback until FK says we have arrived.
        Returns 'ok', 'timeout' or 'cancel'."""
        dur = self._duration_for(q_target)
        self._send(q_target, self.last_cmd[GRIPPER_JOINT], dur)
        period = 1.0 / self._p('feedback_rate')
        t0 = time.time()
        while rclpy.ok():
            if gh.is_cancel_requested:
                return 'cancel'
            d = self._distance_mm(xyz)
            gh.publish_feedback(self._fb(status, d))
            # only accept "arrived" after the commanded motion time has (almost) elapsed
            if d <= self._p('tolerance_mm') and time.time() - t0 > 0.5 * dur:
                return 'ok'
            if time.time() - t0 > dur + self._p('move_timeout'):
                return 'timeout'
            time.sleep(period)
        return 'cancel'

    def _gripper(self, gh, target, status):
        """Status 1 / 3: move joint5 and wait until it is there."""
        q_arm = [self.last_cmd[j] for j in ARM_JOINTS]
        self._send(q_arm, target, 1.0)
        period = 1.0 / self._p('feedback_rate')
        t0 = time.time()
        while rclpy.ok():
            if gh.is_cancel_requested:
                return 'cancel'
            gh.publish_feedback(self._fb(status, 0))
            if GRIPPER_JOINT in self.joint_pos:
                if abs(self.joint_pos[GRIPPER_JOINT] - target) < self._p('gripper_tol') \
                        and time.time() - t0 > 0.5:
                    return 'ok'
            elif time.time() - t0 > 1.5:      # no feedback for the gripper: just wait
                return 'ok'
            if time.time() - t0 > 5.0:
                return 'timeout'
            time.sleep(period)
        return 'cancel'

    # ------------------------------------------------------------ action
    def execute(self, gh):
        result = PickAndPlace.Result()
        result.success = False
        pick, drop = gh.request.pick_pose.position, gh.request.drop_pose.position

        # IK for both poses up front: reject unreachable goals immediately
        q_pick, q_drop = self._solve(gh.request.pick_pose), self._solve(gh.request.drop_pose)
        if q_pick is None or q_drop is None:
            self.get_logger().error('Goal rejected: %s pose is unreachable'
                                    % ('pick' if q_pick is None else 'drop'))
            gh.abort()
            return result

        # wait for the first /joint_states
        t0 = time.time()
        while self._arm_q() is None and time.time() - t0 < 5.0:
            time.sleep(0.1)
        if self._arm_q() is None:
            self.get_logger().error('No /joint_states received')
            gh.abort()
            return result
        # approach the object with the gripper open (it closes in status 1)
        self.last_cmd[GRIPPER_JOINT] = self._p('gripper_open')

        steps = [
            ('move', 0, q_pick, (pick.x, pick.y, pick.z), 'moving to object'),
            ('grip', 1, self._p('gripper_closed'), None, 'gripping the object'),
            ('move', 2, q_drop, (drop.x, drop.y, drop.z), 'moving the object'),
            ('grip', 3, self._p('gripper_open'), None, 'dropping the object'),
        ]
        for kind, status, arg, xyz, label in steps:
            self.get_logger().info('status %d: %s' % (status, label))
            if kind == 'move':
                outcome = self._move(gh, arg, xyz, status)
            else:
                outcome = self._gripper(gh, arg, status)
            if outcome == 'cancel':
                gh.canceled()
                return result
            if outcome == 'timeout':
                self.get_logger().error('Timeout in status %d' % status)
                gh.abort()
                return result

        gh.succeed()
        result.success = True
        self.get_logger().info('pick and place finished')
        return result


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
