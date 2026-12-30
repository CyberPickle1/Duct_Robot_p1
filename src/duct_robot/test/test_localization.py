"""Drives a robot with skidding wheels and a noisy gyro along the start of the route."""

import math
from pathlib import Path

import numpy as np
import pytest

from duct_robot.duct_map import OUTSIDE, DuctMap, NarrowSectionDetector
from duct_robot.ekf import GRAVITY, Ekf
from duct_robot.route_file import load_route
from duct_robot.route_planner import downsample
from duct_robot.wall_map import WallMap
from duct_robot.waypoint_controller import WaypointController

MAPS = Path(__file__).parents[2] / 'duct_robot_bringup' / 'maps'
pytestmark = pytest.mark.skipif(not MAPS.exists(), reason='needs the source tree')
DT = 0.01
FRONT = 0.085  # from the turning point to the front of the robot


def drive(duration, use_walls, seed=0):
    """Steer on the estimate only. Returns the true and the estimated positions."""
    random = np.random.default_rng(seed)
    duct_map = DuctMap.load(MAPS / 'cleanduct3.npz')
    walls = WallMap.load(MAPS / 'cleanduct3_walls.npz')
    route, targets = load_route(MAPS / 'cleanduct3_route.npz')
    controller = WaypointController(
        duct_map.to_world(downsample(route, 10, keep=targets)), duct_map.to_world(targets),
        NarrowSectionDetector(duct_map).is_narrow)

    x, y = duct_map.to_world(route[0]) - (FRONT, 0.0)
    yaw = v = w = 0.0
    ekf = Ekf([x, y, 0.0])
    bias = 0.005
    log = []
    for step in range(int(duration / DT)):
        standstill = step < 200
        yaw += w * DT
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT

        gyro = np.array([0.0, 0.0, w + bias]) + random.normal(0.0, 0.005, 3)
        speed = v + random.normal(0.0, 0.01)
        turn_rate = 1.9 * w + random.normal(0.0, 0.1)
        if standstill:
            ekf.update_standstill(gyro)
            ekf.predict(0.0, gyro, DT)
            continue
        ekf.update_turn_rate(turn_rate, gyro)
        ekf.predict(speed, gyro, DT)
        ekf.update_gravity(np.array([0.0, w * v, GRAVITY]) + random.normal(0, 0.3, 3), speed, gyro)
        if use_walls and step % 20 == 0:
            ekf.update_walls(camera_view(walls, x, y, yaw, random), walls)

        ex, ey, eyaw = ekf.x[0], ekf.x[1], ekf.x[5]
        v, w = controller.update(
            ex + FRONT * math.cos(eyaw), ey + FRONT * math.sin(eyaw), eyaw)
        log.append((x, y, ex, ey))
    log = np.array(log)
    return duct_map, log[:, :2], log[:, 2:]


def camera_view(walls, x, y, yaw, random, reach=1.5, half_angle=0.5):
    """Wall points in front of the robot, with 5 mm of noise."""
    c, s = math.cos(yaw), math.sin(yaw)
    points = (walls.points - (x, y)) @ np.array([[c, -s], [s, c]])
    ahead = points[(np.hypot(*points.T) < reach)
                   & (np.abs(np.arctan2(points[:, 1], points[:, 0])) < half_angle)]
    picked = ahead[::max(1, len(ahead) // 60)]
    picked = picked + random.normal(0.0, 0.005, picked.shape)
    return np.column_stack((picked, np.full(len(picked), 0.15)))


def test_the_robot_stays_in_the_duct_when_it_only_knows_the_estimate():
    duct_map, true, estimate = drive(70.0, use_walls=True)
    error = np.hypot(*(estimate - true).T)
    assert np.hypot(*np.diff(true, axis=0).T).sum() > 25.0, 'it should drive past the S-bend'
    assert error.max() < 0.08
    assert error[-1000:].max() < 0.04
    cells = np.round((true - duct_map.origin) / duct_map.resolution).astype(int)
    assert (duct_map.grid[tuple(cells.T)] != OUTSIDE).all()


def test_without_the_walls_the_position_drifts():
    _, true, estimate = drive(40.0, use_walls=False)
    assert np.hypot(*(estimate[-1] - true[-1])) > 0.03


def test_wall_normals_point_into_the_duct():
    duct_map = DuctMap.load(MAPS / 'cleanduct3.npz')
    walls = WallMap.load(MAPS / 'cleanduct3_walls.npz')
    cells = np.round((walls.points + 0.06 * walls.normals - duct_map.origin)
                     / duct_map.resolution).astype(int)
    assert (duct_map.grid[tuple(cells.T)] != OUTSIDE).all()
    assert np.allclose(np.hypot(*walls.normals.T), 1.0)
