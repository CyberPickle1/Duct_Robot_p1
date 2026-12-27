"""Drives the robot along the planned route through the duct network."""

import math

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, Twist
from message_filters import ApproximateTimeSynchronizer, Subscriber
from nav_msgs.msg import Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray

from duct_robot.duct_map import DuctMap, NarrowSectionDetector
from duct_robot.geometry import quaternion_to_matrix, yaw_from_matrix
from duct_robot.local_planner import LocalPlanner
from duct_robot.route_file import load_route
from duct_robot.route_planner import downsample
from duct_robot.wall_mapper import WallMapper
from duct_robot.waypoint_controller import WaypointController

ODOM_FRAME = 'odom'


class Navigator(Node):
    def __init__(self):
        super().__init__('navigator')
        param = self._param

        duct_map = DuctMap.load(param('map_file', ''))
        route, targets = load_route(param('route_file', ''))
        waypoints = duct_map.to_world(downsample(route, param('waypoint_step', 5), keep=targets))

        self._controller = WaypointController(
            waypoints,
            duct_map.to_world(targets),
            NarrowSectionDetector(duct_map, max_width=param('narrow_width', 0.65)).is_narrow,
            linear_speed=param('linear_speed', 0.5),
            angular_speed=param('angular_speed', 1.0),
            distance_tolerance=param('distance_tolerance', 0.1),
            heading_tolerance=math.radians(param('heading_tolerance_deg', 5.0)),
            target_hold_time=param('target_hold_time', 5.0),
        )
        self._local_planner = LocalPlanner()
        self._mapper = WallMapper()
        self._wall_radius = param('wall_radius', 0.5)
        # base_link is the front left corner; navigate with the front centre instead.
        self._reference_offset = np.array(param('reference_offset', [0.0, -0.048202, 0.0]))

        self._position = None
        self._yaw = 0.0
        self._walls = np.empty((0, 3))
        self._was_reversing = False
        self._reported_targets = 0
        self._reported_finish = False

        self._cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self._clean_pub = self.create_publisher(PointCloud2, '/clean_point_cloud', 10)
        self._map_pub = self.create_publisher(PointCloud2, '/stitched_point_cloud', 10)
        self._wall_pub = self.create_publisher(PointCloud2, '/wall_point_cloud', 10)
        self._path_pub = self.create_publisher(Path, 'planned_path', 10)
        self._pose_pub = self.create_publisher(MarkerArray, 'robot_pose_marker', 10)
        self._target_pub = self.create_publisher(MarkerArray, 'better_targets_markers', 10)

        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self._sync = ApproximateTimeSynchronizer(
            [Subscriber(self, Odometry, '/odom'),
             Subscriber(self, PointCloud2, '/camera/depth_camera_sensor/points')],
            queue_size=10, slop=param('sync_slop', 0.005))
        self._sync.registerCallback(self._on_cloud)
        self.create_timer(1.0, self._publish_path)

        self.get_logger().info(
            f'Loaded {len(waypoints)} waypoints and {len(targets)} targets, '
            f'processing point clouds on {self._mapper.device}')

    def _param(self, name, default):
        return self.declare_parameter(name, default).value

    def _on_odom(self, msg):
        pose = msg.pose.pose
        rotation = quaternion_to_matrix(pose.orientation)
        origin = np.array([pose.position.x, pose.position.y, pose.position.z])
        self._position = origin + rotation @ self._reference_offset
        self._yaw = yaw_from_matrix(rotation)
        x, y, _ = self._position

        controller = self._controller
        linear, angular = controller.update(
            x, y, self._yaw, self.get_clock().now().nanoseconds * 1e-9)
        cmd = Twist()
        cmd.linear.x = float(linear)
        cmd.angular.z = float(angular)
        self._cmd_pub.publish(cmd)

        self._avoid_walls(x, y)
        self._log_progress()
        self._publish_pose()

    def _avoid_walls(self, x, y):
        if len(self._walls) == 0:
            return
        near = np.linalg.norm(self._walls - self._position, axis=1) <= self._wall_radius
        controller = self._controller
        shifted = self._local_planner.adjust(
            (x, y, self._yaw), controller.waypoints, controller.index,
            self._walls[near, :2], reverse=controller.reversing, narrow=controller.in_narrow)
        if shifted is not None:
            self._publish_better_target(shifted)

    def _on_cloud(self, odom, cloud):
        if self._position is None:
            return
        points = point_cloud2.read_points_numpy(
            cloud, field_names=('x', 'y', 'z'), skip_nans=True).reshape(-1, 3)
        pose = odom.pose.pose
        clean = self._mapper.add(
            points, quaternion_to_matrix(pose.orientation),
            np.array([pose.position.x, pose.position.y, pose.position.z]))
        self._walls = self._mapper.walls(self._position[2])

        header = Header(stamp=cloud.header.stamp, frame_id=ODOM_FRAME)
        for publisher, data in ((self._clean_pub, clean), (self._map_pub, self._mapper.cloud),
                                (self._wall_pub, self._walls)):
            if len(data) > 0:
                publisher.publish(point_cloud2.create_cloud_xyz32(header, data))

    def _log_progress(self):
        controller, log = self._controller, self.get_logger()
        if controller.targets_reached > self._reported_targets:
            self._reported_targets = controller.targets_reached
            log.info(f'Target {self._reported_targets}/{len(controller.targets)} reached')
        if controller.reversing != self._was_reversing:
            self._was_reversing = controller.reversing
            log.info('Dead end in narrow duct, reversing' if self._was_reversing
                     else 'Left narrow duct, driving forward')
        if controller.finished and not self._reported_finish:
            self._reported_finish = True
            log.info('Route complete')

    def _publish_path(self):
        if self._position is None:
            return
        path = Path()
        path.header.frame_id = ODOM_FRAME
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y in self._controller.waypoints:
            pose = PoseStamped(header=path.header)
            pose.pose.position = self._point(x, y)
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self._path_pub.publish(path)

    def _publish_pose(self):
        x, y, _ = self._position
        body = self._marker('robot_pose', 0, Marker.SPHERE, (0.13, 0.2, 0.2))
        body.pose.position = self._point(x, y)
        heading = self._marker('robot_heading', 1, Marker.ARROW, (0.05, 0.1, 0.1))
        tip = self._point(x + 0.3 * math.cos(self._yaw), y + 0.3 * math.sin(self._yaw))
        heading.points = [self._point(x, y), tip]
        self._pose_pub.publish(MarkerArray(markers=[body, heading]))

    def _publish_better_target(self, target):
        marker = self._marker('better_target', 0, Marker.SPHERE, (0.15, 0.15, 0.15))
        marker.pose.position = self._point(*target)
        self._target_pub.publish(MarkerArray(markers=[marker]))

    def _point(self, x, y):
        return Point(x=float(x), y=float(y), z=float(self._position[2]))

    def _marker(self, namespace, marker_id, marker_type, scale):
        marker = Marker(ns=namespace, id=marker_id, type=marker_type, action=Marker.ADD)
        marker.header.frame_id = ODOM_FRAME
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.pose.orientation.w = 1.0
        marker.scale.x, marker.scale.y, marker.scale.z = scale
        marker.color.r = marker.color.a = 1.0
        return marker


def main(args=None):
    rclpy.init(args=args)
    node = Navigator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
