import numpy as np

from duct_robot.local_planner import LocalPlanner


def corridor(lower, upper):
    x = np.linspace(0.0, 1.0, 60)
    return np.vstack((np.column_stack((x, np.full_like(x, lower))),
                      np.column_stack((x, np.full_like(x, upper)))))


def test_whole_footprint_is_checked():
    planner = LocalPlanner()
    for corner in ([-0.14, 0.06], [-0.14, -0.06], [-0.01, 0.06], [-0.01, -0.06]):
        assert planner.collides(np.zeros(2), 0.0, np.array([corner]))
    assert not planner.collides(np.zeros(2), 0.0, np.array([[0.05, 0.0]]))


def test_centred_waypoint_is_left_alone():
    waypoints = np.array([[0.0, 0.0], [0.25, 0.0]])
    assert LocalPlanner().adjust((0, 0, 0), waypoints, 1, corridor(-0.4, 0.4)) is None


def test_waypoint_near_a_wall_is_shifted_away():
    waypoints = np.array([[0.0, 0.0], [0.25, 0.0], [0.5, 0.0]])
    shifted = LocalPlanner().adjust((0, 0, 0), waypoints, 1, corridor(-0.04, 0.4))
    assert shifted[1] > 0.02
