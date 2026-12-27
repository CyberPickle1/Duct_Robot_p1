"""Builds a rolling 3D map from depth clouds and extracts the duct walls."""

import numpy as np
import open3d as o3d

# camera_depth_optical_frame (z forward) -> camera_link (x forward)
OPTICAL_TO_LINK = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def select_device():
    """Use the GPU when Open3D was built with CUDA and one is present."""
    return o3d.core.Device('CUDA:0' if o3d.core.cuda.is_available() else 'CPU:0')


class WallMapper:
    def __init__(self, *, camera_offset=(0.0, -0.05, 0.0), max_range=3.0, voxel_size=0.02,
                 map_radius=5.0, wall_band=(0.1, 0.2), device=None):
        """
        camera_offset: camera position in base_link (y is left, the camera is right of the origin).
        map_radius: points further than this from the robot are forgotten.
        wall_band: height range above the robot in which points count as wall.
        """
        self.camera_offset = np.asarray(camera_offset)
        self.max_range = max_range
        self.voxel_size = voxel_size
        self.map_radius = map_radius
        self.wall_band = wall_band
        self.device = device or select_device()
        self.cloud = np.empty((0, 3), dtype=np.float32)

    def add(self, points, rotation, position):
        """Add an (N, 3) optical-frame cloud taken at the given robot pose.

        Returns the filtered cloud in the odom frame.
        """
        points = points[np.isfinite(points).all(axis=1)]
        points = points[np.sum(points ** 2, axis=1) <= self.max_range ** 2]
        in_robot = points @ OPTICAL_TO_LINK.T + self.camera_offset
        in_odom = self._voxel_filter(in_robot @ rotation.T + position)

        merged = self._voxel_filter(np.vstack((self.cloud, in_odom)))
        near = np.sum((merged[:, :2] - position[:2]) ** 2, axis=1) <= self.map_radius ** 2
        self.cloud = merged[near]
        return in_odom

    def walls(self, robot_z):
        height = self.cloud[:, 2] - robot_z
        return self.cloud[(height > self.wall_band[0]) & (height < self.wall_band[1])]

    def _voxel_filter(self, points):
        points = points.astype(np.float32)
        if len(points) == 0:
            return points
        cloud = o3d.t.geometry.PointCloud(o3d.core.Tensor(points, device=self.device))
        return cloud.voxel_down_sample(self.voxel_size).point.positions.cpu().numpy()
