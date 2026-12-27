"""Moves upcoming waypoints away from walls seen by the depth camera."""

import math

import numpy as np

from duct_robot.geometry import normalize_angle

RADIUS_STEP = 0.05
ANGLE_STEP = math.radians(2)


class LocalPlanner:
    """Samples candidates around a waypoint and scores collision-free shifts.

    A candidate is weighted by a Gaussian probability ``p`` around the expected
    distance and the current heading. Risky candidates are shifted in a half-circle
    fan, and the shift with the lowest cost wins:

        cost = (angle_w * angle + risk_w * risk + radius_w * shift) * (1 - p)

    The waypoint itself only moves if the robot would touch a wall there. It moves
    sideways, by at most ``max_shift`` from the planned route.
    """

    def __init__(self, *, robot_length=0.195, robot_width=0.16, front_overhang=0.025,
                 clearance=0.015,
                 distance_tolerance=0.1, angle_tolerance=math.radians(5),
                 shift_distance=0.05, risk_sigma=0.1, min_probability=0.05,
                 acceptable_risk=0.1, collision_ratio=0.01, narrow_max_turn=math.radians(2),
                 angle_weight=1.2, risk_weight=3.0, radius_weight=1.0,
                 chain_limit=3, max_shift=0.05, rear_offset=0.09):
        # Measured from the reference point at the front of the chassis: the body
        # reaches robot_length backwards and the front wheels front_overhang ahead.
        self.x_range = (-robot_length - clearance, front_overhang + clearance)
        self.half_width = robot_width / 2 + clearance
        self.distance_tolerance = distance_tolerance
        self.angle_tolerance = angle_tolerance
        self.shift_distance = shift_distance
        self.risk_sigma = risk_sigma
        self.min_probability = min_probability
        self.acceptable_risk = acceptable_risk
        self.collision_ratio = collision_ratio
        self.narrow_max_turn = narrow_max_turn
        self.angle_weight = angle_weight
        self.risk_weight = risk_weight
        self.radius_weight = radius_weight
        self.chain_limit = chain_limit
        self.max_shift = max_shift
        self.rear_offset = rear_offset
        self._planned = {}  # original position of the waypoints that were moved
        self._fan = np.linspace(-math.pi / 2, math.pi / 2, 31)

    def adjust(self, pose, waypoints, index, walls, *, reverse=False, narrow=False):
        """Move ``waypoints[index]`` in place if the robot would touch a wall there.

        walls: (N, 2) wall points near the robot. Up to ``chain_limit`` following
        waypoints that collide move along with it. Returns the (x, y) of the best
        shift, or None when no candidate is at risk.
        """
        if len(walls) == 0 or index >= len(waypoints):
            return None
        x, y, yaw = pose
        if reverse:
            x -= self.rear_offset * math.cos(yaw)
            y -= self.rear_offset * math.sin(yaw)
            yaw += math.pi  # direction of travel

        heading = yaw
        if index > 0:
            dx, dy = waypoints[index] - waypoints[index - 1]
            heading = math.atan2(dy, dx)

        best_cost, best_point = math.inf, None
        for candidate, p in self._candidates(x, y, yaw, waypoints[index], walls):
            if (p * self._risk(candidate, walls) < self.acceptable_risk
                    and not self.collides(candidate, heading, walls, reverse)):
                continue
            cost, point = self._best_shift(candidate, p, x, y, heading, walls, narrow, reverse)
            if cost < best_cost:
                best_cost, best_point = cost, point
        if best_point is not None:
            self._move(waypoints, index, best_point, heading, walls, reverse)
        return best_point

    def _move(self, waypoints, index, point, heading, walls, reverse):
        left = np.array([-math.sin(heading), math.cos(heading)])
        shift = (point - waypoints[index]) @ left
        for i in range(index, min(index + 1 + self.chain_limit, len(waypoints))):
            if not self.collides(waypoints[i], heading, walls, reverse):
                break
            planned = self._planned.setdefault(i, waypoints[i].copy())
            offset = (waypoints[i] - planned) @ left + shift
            moved = planned + np.clip(offset, -self.max_shift, self.max_shift) * left
            if self.collides(moved, heading, walls, reverse):
                break
            waypoints[i] = moved

    def collides(self, position, heading, walls, reverse=False):
        """True if more than ``collision_ratio`` of the walls are in the footprint.

        heading: direction of travel. position: the point of the robot that leads.
        """
        back, front = self.x_range
        if reverse:
            back, front = -front - self.rear_offset, -back - self.rear_offset
        c, s = math.cos(heading), math.sin(heading)
        local = (walls - position) @ np.array([[c, -s], [s, c]])
        inside = ((local[:, 0] >= back) & (local[:, 0] <= front)
                  & (np.abs(local[:, 1]) <= self.half_width))
        return np.count_nonzero(inside) > self.collision_ratio * len(walls)

    def _risk(self, position, walls):
        nearest_sq = np.min(np.sum((walls - position) ** 2, axis=1))
        return math.exp(-nearest_sq / (2 * self.risk_sigma ** 2))

    def _candidates(self, x, y, yaw, waypoint, walls):
        """Yield visible (position, probability) samples around the waypoint."""
        dx, dy = waypoint[0] - x, waypoint[1] - y
        expected = math.hypot(dx, dy)
        bearing = normalize_angle(math.atan2(dy, dx) - yaw)
        radii = expected + np.arange(0.0, self.distance_tolerance, RADIUS_STEP)
        angles = np.arange(
            bearing - self.angle_tolerance, bearing + self.angle_tolerance, ANGLE_STEP)
        visibility = self._visibility(x, y, yaw, walls)
        sigma_r, sigma_a = self.distance_tolerance / 2, self.angle_tolerance / 2

        for r in radii:
            for a in angles:
                if r > visibility.get(round(normalize_angle(a) / ANGLE_STEP), math.inf):
                    continue
                p = math.exp(-(r - expected) ** 2 / (2 * sigma_r ** 2)
                             - a ** 2 / (2 * sigma_a ** 2))
                if p >= self.min_probability:
                    yield np.array([x + r * math.cos(yaw + a), y + r * math.sin(yaw + a)]), p

    @staticmethod
    def _visibility(x, y, yaw, walls, min_points=3):
        """Free distance per 2-degree sector, seen from the robot."""
        dx, dy = walls[:, 0] - x, walls[:, 1] - y
        sectors = np.round(normalize_angle(np.arctan2(dy, dx) - yaw) / ANGLE_STEP).astype(int)
        distances = np.hypot(dx, dy)
        limits = {}
        for sector in np.unique(sectors):
            hits = distances[sectors == sector]
            limits[int(sector)] = np.median(hits) if len(hits) < min_points else np.min(hits)
        return limits

    def _best_shift(self, candidate, p, x, y, heading, walls, narrow, reverse):
        best_cost, best_point = math.inf, None
        for offset in self._fan:
            direction = heading + offset
            point = candidate + self.shift_distance * np.array(
                [math.cos(direction), math.sin(direction)])
            turn = abs(normalize_angle(math.atan2(point[1] - y, point[0] - x) - heading))
            if narrow and turn > self.narrow_max_turn:
                continue
            if self.collides(point, heading, walls, reverse):
                continue
            cost = (self.angle_weight * turn
                    + self.risk_weight * self._risk(point, walls)
                    + self.radius_weight * self.shift_distance) * (1.0 - p)
            if cost < best_cost:
                best_cost, best_point = cost, point
        return best_cost, best_point
