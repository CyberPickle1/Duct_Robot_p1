"""Nudges upcoming waypoints away from walls seen by the depth camera."""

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
    """

    def __init__(self, *, robot_length=0.195, robot_width=0.16, front_overhang=0.025,
                 clearance=0.015,
                 distance_tolerance=0.1, angle_tolerance=math.radians(5),
                 shift_distance=0.05, risk_sigma=0.1, min_probability=0.05,
                 acceptable_risk=0.1, collision_ratio=0.01, narrow_max_turn=math.radians(2),
                 angle_weight=1.2, risk_weight=3.0, radius_weight=1.0,
                 chain_cost=0.5, chain_limit=3, rear_offset=0.09):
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
        self.chain_cost = chain_cost
        self.chain_limit = chain_limit
        self.rear_offset = rear_offset
        self._fan = np.linspace(-math.pi / 2, math.pi / 2, 31)

    def adjust(self, pose, waypoints, index, walls, *, reverse=False, narrow=False):
        """Find a safer position for ``waypoints[index]``.

        walls: (N, 2) wall points near the robot. Returns the (x, y) of the best
        shift, or None when the nominal route is fine. If the shift is costly, up
        to ``chain_limit`` following waypoints that collide are moved in place.
        """
        if len(walls) == 0 or index >= len(waypoints):
            return None
        x, y, yaw = pose
        if reverse:
            x -= self.rear_offset * math.cos(yaw)
            y -= self.rear_offset * math.sin(yaw)

        heading = yaw
        if index > 0:
            dx, dy = waypoints[index] - waypoints[index - 1]
            heading = math.atan2(dy, dx)

        best_cost, best_point = math.inf, None
        for candidate, p in self._candidates(x, y, yaw, waypoints[index], walls):
            if (p * self._risk(candidate, walls) < self.acceptable_risk
                    and not self.collides(candidate, heading, walls)):
                continue
            cost, point = self._best_shift(candidate, p, x, y, heading, walls, narrow)
            if cost < best_cost:
                best_cost, best_point = cost, point
                if cost >= self.chain_cost:
                    self._shift_following(waypoints, index, point - candidate, heading, walls)
        return best_point

    def collides(self, position, heading, walls):
        """True if more than ``collision_ratio`` of the walls are in the footprint."""
        c, s = math.cos(heading), math.sin(heading)
        local = (walls - position) @ np.array([[c, -s], [s, c]])
        inside = ((local[:, 0] >= self.x_range[0]) & (local[:, 0] <= self.x_range[1])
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
        r_min = max(0.01, expected - self.distance_tolerance)
        radii = np.arange(r_min, expected + self.distance_tolerance, RADIUS_STEP)
        angles = np.arange(
            bearing - self.angle_tolerance, bearing + self.angle_tolerance, ANGLE_STEP)
        visibility = self._visibility(x, y, yaw, walls)
        sigma_r, sigma_a = self.distance_tolerance / 2, self.angle_tolerance / 2

        for r in radii[radii > r_min + 0.1]:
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

    def _best_shift(self, candidate, p, x, y, heading, walls, narrow):
        best_cost, best_point = math.inf, None
        for offset in self._fan:
            direction = heading + offset
            point = candidate + self.shift_distance * np.array(
                [math.cos(direction), math.sin(direction)])
            turn = abs(normalize_angle(math.atan2(point[1] - y, point[0] - x) - heading))
            if narrow and turn > self.narrow_max_turn:
                continue
            if self.collides(point, heading, walls):
                continue
            cost = (self.angle_weight * turn
                    + self.risk_weight * self._risk(point, walls)
                    + self.radius_weight * self.shift_distance) * (1.0 - p)
            if cost < best_cost:
                best_cost, best_point = cost, point
        return best_cost, best_point

    def _shift_following(self, waypoints, index, shift, heading, walls):
        for i in range(index + 1, min(index + 1 + self.chain_limit, len(waypoints))):
            if not self.collides(waypoints[i], heading, walls):
                break
            waypoints[i] += shift
