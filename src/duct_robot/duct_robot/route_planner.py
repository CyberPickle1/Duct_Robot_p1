"""Multi-floor, multi-target A* route planning over duct occupancy grids.

Nodes are ``(floor, ix, iy)`` tuples.
"""

import heapq
import math

import numpy as np

from duct_robot.duct_map import DUCT

NEIGHBOURS = ((0, 1), (0, -1), (1, 0), (-1, 0))
CENTRELINE_COST = 0.5      # step cost along the duct centreline
OFF_CENTRELINE_COST = 1.5  # step cost elsewhere: pushes routes away from walls
FLOOR_CHANGE_COST = 2.0


class MultiFloorAStar:
    def __init__(self, floors, connectors=None, skeletons=None):
        """
        floors: list of equally shaped grids, one per floor.
        connectors: {floor: {(ix, iy), ...}}, shafts leading to the floor above.
        skeletons: optional list of centreline masks, one per floor.
        """
        self.floors = floors
        self.connectors = connectors or {}
        self.skeletons = skeletons or [None] * len(floors)

    def is_free(self, node):
        floor, ix, iy = node
        if not 0 <= floor < len(self.floors):
            return False
        grid = self.floors[floor]
        return 0 <= ix < grid.shape[0] and 0 <= iy < grid.shape[1] and grid[ix, iy] == DUCT

    def _successors(self, node):
        floor, ix, iy = node
        skeleton = self.skeletons[floor]
        for dx, dy in NEIGHBOURS:
            successor = (floor, ix + dx, iy + dy)
            if self.is_free(successor):
                on_centreline = skeleton is not None and skeleton[successor[1:]]
                yield successor, CENTRELINE_COST if on_centreline else OFF_CENTRELINE_COST
        for shaft_floor, next_floor in ((floor, floor + 1), (floor - 1, floor - 1)):
            if (ix, iy) in self.connectors.get(shaft_floor, ()):
                successor = (next_floor, ix, iy)
                if self.is_free(successor):
                    yield successor, FLOOR_CHANGE_COST

    def search(self, start, goal):
        """Return the list of nodes from start to goal, or [] if unreachable."""
        if not self.is_free(start) or not self.is_free(goal):
            return []
        g_cost = {start: 0.0}
        f_cost = {start: 0.0}
        parents = {start: None}
        closed = set()
        queue = [(0.0, start)]
        while queue:
            _, node = heapq.heappop(queue)
            if node in closed:
                continue
            closed.add(node)
            if node == goal:
                return _trace(parents, goal)
            for successor, cost in self._successors(node):
                if successor in closed:
                    continue
                g_new = g_cost[node] + cost
                # Steps on the centreline cost less than their length, so this favours
                # speed over a guaranteed optimum.
                f_new = g_new + math.dist(successor, goal)
                if f_new < f_cost.get(successor, math.inf):
                    g_cost[successor] = g_new
                    f_cost[successor] = f_new
                    parents[successor] = node
                    heapq.heappush(queue, (f_new, successor))
        return []


def _trace(parents, node):
    path = []
    while node is not None:
        path.append(node)
        node = parents[node]
    return path[::-1]


def plan_route(planner, start, targets):
    """Visit every target, always driving to the nearest remaining one.

    targets: {floor: [(ix, iy), ...]}. Floors are completed from the start floor
    upwards. Returns (route, unreachable_targets).
    """
    route = [tuple(start)]
    unreachable = []
    for floor in range(start[0], len(planner.floors)):
        remaining = [(floor, *target) for target in targets.get(floor, [])]
        while remaining:
            legs = [leg for t in remaining if (leg := planner.search(route[-1], t))]
            if not legs:
                unreachable.extend(remaining)
                break
            leg = min(legs, key=len)
            route.extend(leg[1:])
            remaining.remove(leg[-1])

        if not any(targets.get(upper) for upper in range(floor + 1, len(planner.floors))):
            break
        shafts = planner.connectors.get(floor, ())
        legs = [leg for s in shafts if (leg := planner.search(route[-1], (floor + 1, *s)))]
        if not legs:
            for upper in range(floor + 1, len(planner.floors)):
                unreachable.extend((upper, *t) for t in targets.get(upper, []))
            break
        route.extend(min(legs, key=len)[1:])
    return route, unreachable


def order_targets(route, targets):
    """Return the targets of one floor in the order the route first visits them."""
    wanted = {tuple(target) for target in targets}
    visited = dict.fromkeys(cell for cell in map(tuple, route) if cell in wanted)
    return list(visited)


def downsample(route, step, keep=()):
    """Keep every ``step``-th waypoint, the last one, and all cells in ``keep``."""
    route = np.asarray(route)
    keep = {tuple(cell) for cell in keep}
    selected = [i % step == 0 or i == len(route) - 1 or tuple(cell) in keep
                for i, cell in enumerate(route)]
    return route[selected]
