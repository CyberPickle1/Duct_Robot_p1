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
        duct_map.to_world(downsample(route, 10, keep=targets)), duct_map.to_world(targets),
        NarrowSectionDetector(duct_map).is_narrow)
    (x, y), yaw, t = duct_map.to_world(route[0]), 0.0, 0.0
    trajectory = []
    while not controller.finished and t < time_limit:
        v, w = controller.update(x, y, yaw)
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
    assert controller.update(0.0, 0.0, 0.0) == (0.0, 0.0)
    assert controller.finished
    assert controller.update(1.0, 1.0, 0.0) == (0.0, 0.0)


def test_narrow_dead_end_is_left_in_reverse():
    controller = WaypointController(
        np.array([[1.0, 0.0], [0.0, 0.0]]), [(1.0, 0.0)], lambda x, y: True)
    assert controller.update(1.0, 0.0, 0.0) == pytest.approx((-0.5, 0.0))


def test_narrow_dead_end_entered_in_reverse_is_left_forwards():
    controller = WaypointController(
        np.array([[1.0, 0.0], [0.0, 0.0]]), [(1.0, 0.0)], lambda x, y: True)
    assert controller.update(0.5, 0.0, math.pi) == pytest.approx((-0.5, 0.0))
    assert controller.update(0.9, 0.0, math.pi) == pytest.approx((0.5, 0.0))


@pytest.mark.parametrize('offset', [-0.03, 0.0, 0.03])
@pytest.mark.parametrize('first', np.arange(0.70, 0.96, 0.02))
def test_robot_does_not_turn_around_in_a_narrow_dead_end(first, offset):
    # Dead end at x = 1, slightly off the robot's line; way back in 25 cm steps.
    way_back = [(x, 0.0) for x in np.arange(first, -1.0, -0.25)]
    controller = WaypointController(
        np.array([(1.0, offset), *way_back]), [(1.0, offset)], lambda x, y: True)
    x, y, yaw, t = 0.75, 0.0, 0.0, 0.0
    while not controller.finished and t < 30.0:
        v, w = controller.update(x, y, yaw)
        yaw += w * 0.02
        x += v * math.cos(yaw) * 0.02
        y += v * math.sin(yaw) * 0.02
        t += 0.02
        assert abs(yaw) < math.radians(30)
    assert controller.finished
