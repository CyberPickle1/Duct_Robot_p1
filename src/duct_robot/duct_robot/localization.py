"""Estimates the robot's pose from wheel speeds, IMU and depth camera with an EKF."""

from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import TransformBroadcaster

from duct_robot.ekf import Ekf
from duct_robot.geometry import OPTICAL_TO_LINK, matrix_to_quaternion
from duct_robot.wall_map import WallMap

LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def select_wall_points(points, rotation, band, max_range, count):
    """Pick up to ``count`` robot-frame points at wall height, whatever the slope."""
    points = points[np.isfinite(points).all(axis=1)]
    height = points @ rotation[2]
    points = points[(height > band[0]) & (height < band[1])
                    & (np.sum(points ** 2, axis=1) < max_range ** 2)]
    if len(points) <= count:
        return points
    return points[np.linspace(0, len(points) - 1, count).astype(int)]


class Localization(Node):
    def __init__(self):
        super().__init__('localization')
        param = self._param
        start = param('start', [7.8, -1.03, 2.817])  # base_link in the odom frame
        # The robot turns about the point between its wheels, where the IMU is.
        self._centre = np.array(param('centre_offset', [-0.08522, -0.048202, 0.0]))
        self._camera = np.array(param('camera_offset', [0.0, -0.05, 0.0])) - self._centre
        self._ekf = Ekf(np.array(start) + self._centre)
        self._standstill = param('standstill_time', 2.0)
        self._walls = WallMap.load(param('walls_file', '')) if param('use_walls', True) else None
        self._wall_period = 1.0 / param('wall_rate', 10.0)
        self._wall_band = param('wall_band', [0.1, 0.2])
        self._wall_range = param('wall_range', 3.0)
        self._wall_points = param('wall_points', 150)

        self._speed = 0.0
        self._gyro = np.zeros(3)
        self._start_time = None
        self._last_imu = None
        self._last_walls = -np.inf
        self._history = deque(maxlen=200)  # (time, state) of the last two seconds

        self._odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self._tf = TransformBroadcaster(self)
        self.create_subscription(
            Odometry, '/wheel/odom', self._on_wheels, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self._on_imu, qos_profile_sensor_data)
        if self._walls is not None:
            self.create_subscription(
                PointCloud2, '/camera/depth_camera_sensor/points', self._on_cloud, LATEST)

    def _param(self, name, default):
        return self.declare_parameter(name, default).value

    @property
    def _calibrating(self):
        """Keep the robot waiting while the gyro bias is measured at standstill."""
        return (self._last_imu is None
                or self._last_imu - self._start_time < self._standstill)

    def _on_wheels(self, msg):
        self._speed = msg.twist.twist.linear.x
        if not self._calibrating:
            self._ekf.update_turn_rate(msg.twist.twist.angular.z, self._gyro)

    def _on_imu(self, msg):
        now = seconds(msg.header.stamp)
        if self._last_imu is None:
            self._start_time = self._last_imu = now
            return
        dt, self._last_imu = now - self._last_imu, now
        if dt <= 0.0:
            return
        gyro, accel = msg.angular_velocity, msg.linear_acceleration
        self._gyro = np.array([gyro.x, gyro.y, gyro.z])
        if self._calibrating:
            self._ekf.update_standstill(self._gyro)
        self._ekf.predict(0.0 if self._calibrating else self._speed, self._gyro, dt)
        self._ekf.update_gravity([accel.x, accel.y, accel.z], self._speed, self._gyro)
        self._history.append((now, self._ekf.x.copy()))
        if not self._calibrating:
            self._publish(msg.header.stamp)

    def _on_cloud(self, msg):
        stamp = seconds(msg.header.stamp)
        if not self._history or stamp - self._last_walls < self._wall_period:
            return
        # The robot has moved on since the image was taken: use the pose of that moment.
        time, pose = min(self._history, key=lambda entry: abs(entry[0] - stamp))
        if abs(time - stamp) > 0.02:
            return
        self._last_walls = stamp
        points = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'))
        points = points.reshape(-1, 3)[::2] @ OPTICAL_TO_LINK.T + self._camera
        points = select_wall_points(points, self._ekf.rotation, self._wall_band,
                                    self._wall_range, self._wall_points)
        if len(points) > 0:
            self._ekf.update_walls(points, self._walls, pose)

    def _publish(self, stamp):
        rotation = self._ekf.rotation
        x, y, z = map(float, self._ekf.position - rotation @ self._centre)
        qx, qy, qz, qw = matrix_to_quaternion(rotation)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        pose, twist = odom.pose, odom.twist.twist
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
        orientation = pose.pose.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = qx, qy, qz, qw
        pose.covariance = self._ekf.P[:6, :6].ravel().tolist()
        twist.linear.x = self._speed
        twist.angular.z = float(self._gyro[2] - self._ekf.x[8])
        self._odom_pub.publish(odom)

        transform = TransformStamped(header=odom.header, child_frame_id='base_link')
        shift = transform.transform.translation
        shift.x, shift.y, shift.z = x, y, z
        transform.transform.rotation = orientation
        self._tf.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = Localization()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
