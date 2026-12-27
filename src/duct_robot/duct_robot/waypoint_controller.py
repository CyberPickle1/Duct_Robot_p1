"""Follows the route line by line and reverses out of narrow dead ends."""

import math

from duct_robot.geometry import normalize_angle

STEERING_GAIN = 2.0  # rad/s of correction per rad of heading error while driving


class WaypointController:
    def __init__(self, waypoints, targets, is_narrow, *, linear_speed=0.5,
                 angular_speed=1.0, distance_tolerance=0.03, lookahead=0.15,
                 heading_tolerance=math.radians(5), pivot_angle=math.radians(20),
                 target_tolerance=0.1, rear_offset=0.09, exit_distance=0.3):
        """
        waypoints: mutable (N, 2) array of world positions to follow.
        targets: positions to visit (x, y).
        is_narrow: callable (x, y) -> bool, true where turning is impossible.
        distance_tolerance: a waypoint is passed this far before drawing level with it.
        lookahead: distance over which sideways errors are steered out.
        pivot_angle: heading errors above this are corrected by turning on the spot
            until they are below heading_tolerance, smaller ones while driving.
        rear_offset: distance from the front to the point that leads in reverse.
        exit_distance: how far to leave a narrow duct before facing forward again.
        """
        self.waypoints = waypoints
        self.targets = targets
        self.is_narrow = is_narrow
        self.linear_speed = linear_speed
        self.angular_speed = angular_speed
        self.distance_tolerance = distance_tolerance
        self.lookahead = lookahead
        self.heading_tolerance = heading_tolerance
        self.pivot_angle = pivot_angle
        self.target_tolerance = target_tolerance
        self.rear_offset = rear_offset
        self.exit_distance = exit_distance

        self.index = 0
        self.reversing = False
        self.in_narrow = False
        self._pending = [tuple(target) for target in targets]
        self._pivoting = False
        self._start = None
        self._narrow_exit = (math.inf, math.inf)  # last position in a narrow duct

    @property
    def targets_reached(self):
        return len(self.targets) - len(self._pending)

    @property
    def finished(self):
        return self.index >= len(self.waypoints)

    def update(self, x, y, yaw):
        """Return the (linear, angular) velocity command for the current pose."""
        if self._start is None:
            self._start = (x, y)
        self.in_narrow = self.is_narrow(x, y)
        if self.in_narrow:
            self._narrow_exit = (x, y)
        elif math.dist((x, y), self._narrow_exit) > self.exit_distance:
            self.reversing = False

        error = self._heading_error(x, y, yaw)
        if error is not None and self.in_narrow and abs(error) > math.pi / 2:
            # No room to turn around: carry on with the other end in front.
            self.reversing = not self.reversing
            error = self._heading_error(x, y, yaw)
        if error is None:
            return 0.0, 0.0
        self._update_targets(*self._leading_end(x, y, yaw)[:2])
        return self._steer(error, -self.linear_speed if self.reversing else self.linear_speed)

    def _leading_end(self, x, y, yaw):
        """Position and direction of the end of the robot that goes first."""
        if not self.reversing:
            return x, y, yaw
        return (x - self.rear_offset * math.cos(yaw), y - self.rear_offset * math.sin(yaw),
                yaw + math.pi)

    def _heading_error(self, x, y, yaw):
        """Skip the waypoints already passed and aim along the line to the next one.

        Returns None once there are no waypoints left.
        """
        x, y, yaw = self._leading_end(x, y, yaw)
        while not self.finished:
            goal_x, goal_y = self.waypoints[self.index]
            from_x, from_y = self.waypoints[self.index - 1] if self.index else self._start
            line = math.atan2(goal_y - from_y, goal_x - from_x)
            c, s = math.cos(line), math.sin(line)
            remaining = (goal_x - x) * c + (goal_y - y) * s
            if remaining >= self.distance_tolerance:
                sideways = (goal_y - y) * c - (goal_x - x) * s
                return normalize_angle(line + math.atan2(sideways, self.lookahead) - yaw)
            self.index += 1
        return None

    def _steer(self, error, speed):
        limit = self.heading_tolerance if self._pivoting else self.pivot_angle
        self._pivoting = abs(error) > limit
        if self._pivoting:
            return 0.0, math.copysign(self.angular_speed, error)
        correction = STEERING_GAIN * error
        return speed, max(-self.angular_speed, min(self.angular_speed, correction))

    def _update_targets(self, x, y):
        self._pending = [target for target in self._pending
                         if math.dist((x, y), target) > self.target_tolerance]
