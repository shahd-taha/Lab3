#!/usr/bin/env python3
import math
import time
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory
import serial 

# joint5 = gripper (added for Lab 3)
JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']


class HardwareBridge(Node):
    def __init__(self):
        super().__init__('hardware_bridge')

        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)
        # Flip a joint's direction if the real servo turns the opposite way to Gazebo
        self.declare_parameter('invert', [False] * len(JOINT_NAMES))

        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value
        self.invert = list(self.get_parameter('invert').value)
        # tolerate a shorter list (e.g. the old 4-value form)
        self.invert += [False] * (len(JOINT_NAMES) - len(self.invert))

        try:
            self.ser = serial.Serial(port, baud, timeout=0)
        except serial.SerialException as e:
            self.get_logger().fatal(f'Cannot open {port}: {e}')
            raise SystemExit(1)

        # Opening the port resets the Uno; wait for the bootloader to finish
        self.get_logger().info(f'Opened {port} @ {baud}, waiting for Arduino reset...')
        time.sleep(2.0)
        self.ser.reset_input_buffer()

        self.last_deg = [90] * len(JOINT_NAMES)  # home pose
        self.rx_buf = ''

        self.create_subscription(JointTrajectory, '/arm_controller/joint_trajectory', self.on_trajectory, 10)
        self.create_timer(0.05, self.read_serial)  # print Arduino replies
        self.get_logger().info('Hardware bridge ready, listening on /arm_controller/joint_trajectory')

    def on_trajectory(self, msg: JointTrajectory):
        if not msg.points:
            return
        point = msg.points[-1] 
        if len(point.positions) != len(msg.joint_names):
            self.get_logger().warn('positions and joint_names have different lengths, ignored')
            return

        for name, rad in zip(msg.joint_names, point.positions):
            if name in JOINT_NAMES:
                i = JOINT_NAMES.index(name)
                if self.invert[i]:
                    rad = -rad
                deg = 90.0 + math.degrees(rad)                         # 0 rad -> 90 deg
                self.last_deg[i] = int(round(max(0.0, min(180.0, deg))))  # clamp 0..180

        t = point.time_from_start
        move_ms = int(t.sec * 1000 + t.nanosec / 1e6)

        line = '<' + ','.join(str(d) for d in self.last_deg) + f',{move_ms}>\n'
        self.ser.write(line.encode('ascii'))
        self.get_logger().info(f'Sent {line.strip()}')

    def read_serial(self):
        data = self.ser.read(self.ser.in_waiting or 1)
        if not data:
            return
        self.rx_buf += data.decode('ascii', errors='ignore')
        while '\n' in self.rx_buf:
            reply, self.rx_buf = self.rx_buf.split('\n', 1)
            reply = reply.strip()
            if reply.startswith('ERR'):
                self.get_logger().warn(f'Arduino: {reply}')
            elif reply:
                self.get_logger().debug(f'Arduino: {reply}')

    def destroy_node(self):
        if getattr(self, 'ser', None) and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = HardwareBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
