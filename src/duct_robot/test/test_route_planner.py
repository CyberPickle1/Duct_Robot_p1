import numpy as np

from duct_robot.route_planner import MultiFloorAStar, downsample, order_targets, plan_route


def test_route_goes_around_walls():
    grid = np.array([[1, 0, 1], [1, 0, 1], [1, 1, 1]])
    path = MultiFloorAStar([grid]).search((0, 0, 0), (0, 0, 2))
    assert len(path) == 7
    assert all(grid[node[1:]] == 1 for node in path)


def test_unreachable_targets_are_reported():
    grid = np.array([[1, 0, 1]])
    route, unreachable = plan_route(MultiFloorAStar([grid]), (0, 0, 0), {0: [(0, 2)]})
    assert route == [(0, 0, 0)]
    assert unreachable == [(0, 0, 2)]


def test_floors_are_linked_by_connectors():
    grid = np.ones((3, 3), dtype=int)
    planner = MultiFloorAStar([grid, grid], connectors={0: {(1, 1)}})
    route, unreachable = plan_route(planner, (0, 0, 0), {0: [(0, 2)], 1: [(2, 2)]})
    assert not unreachable
    assert (0, 0, 2) in route
    assert route[route.index((1, 1, 1)) - 1] == (0, 1, 1)
    assert route[-1] == (1, 2, 2)


def test_downsample_keeps_the_last_waypoint():
    route = np.arange(12).reshape(6, 2)
    assert downsample(route, 5).tolist() == [[0, 1], [10, 11]]
    assert downsample(route, 4).tolist() == [[0, 1], [8, 9], [10, 11]]


def test_downsample_keeps_requested_cells():
    route = np.arange(12).reshape(6, 2)
    assert downsample(route, 5, keep=[[4, 5]]).tolist() == [[0, 1], [4, 5], [10, 11]]


def test_targets_are_ordered_by_first_visit():
    route = [(0, 0), (0, 1), (0, 0), (0, 2)]
    assert order_targets(route, [[0, 2], [0, 0]]) == [(0, 0), (0, 2)]
