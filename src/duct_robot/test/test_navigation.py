"""Drives an ideal robot (no dynamics, no slip) along the real mission route."""

import math
from pathlib import Path

import numpy as np
import pytest

from duct_robot.duct_map import OUTSIDE, DuctMap, NarrowSectionDetector
from duct_robot.route_file import load_route
from duct_robot.route_planner import downsample
from duct_robot.waypoint_controller import WaypointController

MAPS = Path(__file__).parents[2] / 'duct_robot_bringup' / 'maps'
pytestmark = pytest.mark.skipif(not MAPS.exists(), reason='needs the source tree')


def drive_mission(dt=0.05, time_limit=3000.0):
    """Return the controller and the driven trajectory (t, x, y, yaw, reversing)."""
    duct_map = DuctMap.load(MAPS / 'cleanduct3.npz')
    route, targets = load_route(MAPS / 'cleanduct3_route.npz')
    controller = WaypointController(
        duct_map.to_world(downsample(route, 5, keep=targets)), duct_map.to_world(targets),
        NarrowSectionDetector(duct_map).is_narrow)
    (x, y), yaw, t = duct_map.to_world(route[0]), 0.0, 0.0
    trajectory = []
    while not controller.finished and t < time_limit:
        v, w = controller.update(x, y, yaw, t)
        yaw += w * dt
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        t += dt
        trajectory.append((t, x, y, yaw, controller.reversing))
    return duct_map, controller, np.array(trajectory)


def test_mission_reaches_every_target_inside_the_duct():
    duct_map, controller, trajectory = drive_mission()
    assert controller.finished
    assert controller.targets_reached == len(controller.targets) == 15
    assert trajectory[:, 4].any(), 'dead ends should be reversed out of'
    cells = np.round((trajectory[:, 1:3] - duct_map.origin) / duct_map.resolution).astype(int)
    assert (duct_map.grid[tuple(cells.T)] != OUTSIDE).all()


def test_robot_is_stopped_after_the_last_waypoint():
    controller = WaypointController(np.array([[0.0, 0.0]]), [], lambda x, y: False)
    assert controller.update(0.0, 0.0, 0.0, 0.0) == (0.0, 0.0)
    assert controller.finished
    assert controller.update(1.0, 1.0, 0.0, 1.0) == (0.0, 0.0)


def test_narrow_dead_end_is_left_in_reverse():
    controller = WaypointController(
        np.array([[1.0, 0.0], [0.0, 0.0]]), [(1.0, 0.0)], lambda x, y: True)
    controller.update(1.0, 0.0, 0.0, 0.0)
    assert controller.update(1.0, 0.0, 0.0, 0.1) == (-0.5, 0.0)
