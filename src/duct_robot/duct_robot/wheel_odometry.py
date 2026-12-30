"""Wheel odometry from the encoder speeds, with Gaussian noise on every wheel."""

import math

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


class WheelOdometry(Node):
    def __init__(self):
        super().__init__('wheel_odometry')
        param = self._param
        self._left = param('left_wheels', ['wheel2_joint', 'wheel4_joint'])
        self._right = param('right_wheels', ['wheel1_joint', 'wheel3_joint'])
        self._radius = param('wheel_radius', 0.049)
        self._separation = param('wheel_separation', 0.134)
        self._noise = param('speed_noise', 0.02)
        seed = param('seed', -1)
        self._random = np.random.default_rng(seed if seed >= 0 else None)

        self._x = self._y = self._yaw = 0.0
        self._last = None
        # Not reliable: waiting for receipts next to the large camera clouds delays the speeds.
        self._pub = self.create_publisher(Odometry, '/wheel/odom', qos_profile_sensor_data)
        self.create_subscription(
            JointState, '/joint_states', self._on_joints, qos_profile_sensor_data)

    def _param(self, name, default):
        return self.declare_parameter(name, default).value

    def _side_speed(self, speeds, wheels):
        measured = [speeds[wheel] * self._radius + self._random.normal(0.0, self._noise)
                    for wheel in wheels]
        return sum(measured) / len(measured)

    def _on_joints(self, msg):
        speeds = dict(zip(msg.name, msg.velocity))
        left = self._side_speed(speeds, self._left)
        right = self._side_speed(speeds, self._right)
        speed, turn_rate = (left + right) / 2, (right - left) / self._separation

        # Dead reckoning, for comparison: the filter only uses the speeds.
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = 0.0 if self._last is None else stamp - self._last
        self._last = stamp
        self._yaw += turn_rate * dt
        self._x += speed * math.cos(self._yaw) * dt
        self._y += speed * math.sin(self._yaw) * dt

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = 'wheel_odom'
        odom.child_frame_id = 'imu_link'
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.orientation.z = math.sin(self._yaw / 2)
        odom.pose.pose.orientation.w = math.cos(self._yaw / 2)
        odom.twist.twist.linear.x = speed
        odom.twist.twist.angular.z = turn_rate
        self._pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = WheelOdometry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
