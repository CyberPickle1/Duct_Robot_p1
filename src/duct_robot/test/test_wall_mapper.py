import numpy as np
import pytest

pytest.importorskip('open3d')

from duct_robot.wall_mapper import WallMapper


def optical_view(point, yaw, robot, camera_offset):
    """What the camera sees of a world point: (right, down, forward)."""
    c, s = np.cos(yaw), np.sin(yaw)
    rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    x, y, z = rotation.T @ (point - robot) - camera_offset
    return np.array([[-y, -z, x]]), rotation


def test_a_wall_point_stays_put_while_the_robot_turns():
    # The camera is to the right of base_link, i.e. at negative y.
    wall = np.array([2.0, 0.5, 0.15])
    robot = np.array([0.5, 0.2, 0.0])
    for yaw in (-0.4, 0.0, 0.8):
        points, rotation = optical_view(wall, yaw, robot, np.array([0.0, -0.05, 0.0]))
        assert np.allclose(WallMapper().add(points, rotation, robot), wall, atol=1e-5)
