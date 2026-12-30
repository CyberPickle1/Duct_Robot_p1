import math

import numpy as np
import pytest

from duct_robot.ekf import GRAVITY, Ekf, rotation_matrix
from duct_robot.geometry import matrix_to_quaternion, quaternion_to_matrix
from duct_robot.wall_map import WallMap

DT = 0.01


class Quaternion:
    def __init__(self, values):
        self.x, self.y, self.z, self.w = values


def straight_duct(width=0.4, length=10.0):
    """Two walls along x, at y = +-width / 2."""
    x = np.arange(0.0, length, 0.02)
    left = np.column_stack((x, np.full(len(x), width / 2)))
    right = np.column_stack((x, np.full(len(x), -width / 2)))
    normals = np.vstack((np.tile([0.0, -1.0], (len(x), 1)), np.tile([0.0, 1.0], (len(x), 1))))
    return WallMap(np.vstack((left, right)), normals)


def corner():
    """A wall ahead at x = 1 and one to the left at y = 0.2."""
    s = np.arange(0.0, 1.0, 0.02)
    points = np.vstack((np.column_stack((np.ones(len(s)), s - 0.8)),
                        np.column_stack((s, np.full(len(s), 0.2)))))
    normals = np.vstack((np.tile([-1.0, 0.0], (len(s), 1)), np.tile([0.0, -1.0], (len(s), 1))))
    return WallMap(points, normals)


def seen_from(position, yaw, points):
    """World wall points in the frame of a level robot."""
    points = np.column_stack((points, np.zeros(len(points)))) - position
    return points @ rotation_matrix(0.0, 0.0, yaw)


def test_quaternion_matches_the_rotation():
    rotation = rotation_matrix(0.1, -0.3, 2.5)
    assert np.allclose(quaternion_to_matrix(Quaternion(matrix_to_quaternion(rotation))), rotation)


def test_prediction_jacobian():
    state = np.array([1.0, 2.0, 3.0, 0.1, -0.3, 0.7, 0.01, -0.02, 0.03])
    speed, gyro = 0.5, np.array([0.2, -0.4, 0.8])

    def step(x):
        ekf = Ekf([0.0, 0.0, 0.0])
        ekf.x = x.copy()
        ekf.predict(speed, gyro, DT)
        return ekf.x

    numeric = np.column_stack([
        (step(state + 1e-6 * unit) - step(state - 1e-6 * unit)) / 2e-6 for unit in np.eye(9)])
    ekf = Ekf([0.0, 0.0, 0.0], gyro_noise=0.0, bias_walk=0.0, forward_noise=0.0,
              sideways_noise=0.0, turn_slip=0.0)
    ekf.x = state.copy()
    ekf.P = np.eye(9)
    ekf.predict(speed, gyro, DT)
    assert np.allclose(ekf.P, numeric @ numeric.T, atol=1e-6)


def test_update_is_the_textbook_kalman_update():
    random = np.random.default_rng(0)
    ekf = Ekf([0.0, 0.0, 0.0])
    root = random.normal(size=(9, 9))
    ekf.P = P = root @ root.T
    H, residual, R = random.normal(size=(20, 9)), random.normal(size=20), 0.5 ** 2 * np.eye(20)
    K = P @ H.T @ np.linalg.inv(H @ P @ H.T + R)
    ekf._update(residual, H, 0.5)
    assert np.allclose(ekf.x, K @ residual)
    assert np.allclose(ekf.P, (np.eye(9) - K @ H) @ P)


def test_gyro_bias_is_learnt_at_standstill():
    random = np.random.default_rng(0)
    bias = np.array([0.005, -0.008, 0.01])
    ekf = Ekf([0.0, 0.0, 0.0])
    for _ in range(200):
        gyro = bias + random.normal(0.0, 0.005, 3)
        ekf.update_standstill(gyro)
        ekf.predict(0.0, gyro, DT)
    assert np.allclose(ekf.x[6:], bias, atol=0.0015)
    assert ekf.position == pytest.approx([0.0, 0.0, 0.0])


def test_wheels_correct_the_gyro_bias_while_driving():
    random = np.random.default_rng(0)
    ekf = Ekf([0.0, 0.0, 0.0])
    for _ in range(6000):
        gyro = np.array([0.0, 0.0, 0.01]) + random.normal(0.0, 0.005, 3)
        ekf.predict(0.5, gyro, DT)
        ekf.update_turn_rate(random.normal(0.0, 0.1), gyro)
    assert ekf.x[8] == pytest.approx(0.01, abs=0.004)


def test_gravity_gives_the_slope_and_the_height():
    slope = math.radians(-20)  # nose up
    ekf = Ekf([0.0, 0.0, 0.0])
    ekf.x[4] = slope + math.radians(3)
    gravity = rotation_matrix(0.0, slope, 0.0).T @ [0.0, 0.0, GRAVITY]
    for _ in range(1000):
        ekf.predict(0.0, np.zeros(3), DT)
        ekf.update_gravity(gravity, 0.0, np.zeros(3))
    assert ekf.x[4] == pytest.approx(slope, abs=0.01)
    for _ in range(200):
        ekf.predict(0.5, np.zeros(3), DT)
        ekf.update_gravity(gravity, 0.5, np.zeros(3))
    assert ekf.position[2] == pytest.approx(math.sin(-slope), abs=0.02)


def test_walls_correct_the_sideways_position_and_the_heading():
    duct = straight_duct()
    ekf = Ekf([2.0, 0.03, 0.0], yaw=math.radians(2), position_sigma=0.05, angle_sigma=0.1)
    points = seen_from(np.array([2.0, 0.0, 0.0]), 0.0, duct.points[::20])
    points = points[(points[:, 0] > 0.0) & (points[:, 0] < 2.0)]
    for _ in range(200):
        assert ekf.update_walls(points, duct) == len(points)
    assert ekf.position[1] == pytest.approx(0.0, abs=0.003)
    assert ekf.x[5] == pytest.approx(0.0, abs=math.radians(0.3))


def test_upright_walls_correct_the_tilt():
    duct = straight_duct()
    ekf = Ekf([2.0, 0.0, 0.0], angle_sigma=0.1)
    ekf.x[3] = math.radians(3)
    level = seen_from(np.array([2.0, 0.0, 0.0]), 0.0, duct.points[::10])
    level = level[(level[:, 0] > 0.0) & (level[:, 0] < 2.0)]
    points = np.vstack([level + (0.0, 0.0, height) for height in (0.05, 0.1, 0.15, 0.2)])
    for _ in range(100):
        ekf.update_walls(points, duct)
    assert ekf.x[3] == pytest.approx(0.0, abs=math.radians(0.3))


def test_a_straight_duct_says_nothing_about_the_distance_driven():
    duct = straight_duct()
    ekf = Ekf([2.0, 0.0, 0.0], position_sigma=0.05)
    points = seen_from(np.array([2.05, 0.0, 0.0]), 0.0, duct.points[200:300:5])
    ekf.update_walls(points, duct)
    assert ekf.position[0] == pytest.approx(2.0)
    assert ekf.P[0, 0] == pytest.approx(0.05 ** 2)


def test_a_wall_ahead_corrects_the_distance_driven():
    walls = corner()
    ekf = Ekf([0.05, 0.0, 0.0], position_sigma=0.05)
    points = seen_from(np.zeros(3), 0.0, walls.points[::3])
    for _ in range(20):
        ekf.update_walls(points, walls)
    assert ekf.position == pytest.approx([0.0, 0.0, 0.0], abs=0.005)


def test_points_far_from_the_model_are_ignored():
    duct = straight_duct()
    ekf = Ekf([2.0, 0.0, 0.0])
    before = ekf.x.copy()
    assert ekf.update_walls(np.array([[0.5, 0.0, 0.0]]), duct) == 0
    assert (ekf.x == before).all()
