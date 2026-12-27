"""Turn-then-drive waypoint follower that reverses out of narrow dead ends."""

import math

from duct_robot.geometry import normalize_angle


class WaypointController:
    def __init__(self, waypoints, targets, is_narrow, *, linear_speed=0.5,
                 angular_speed=1.0, distance_tolerance=0.1,
                 heading_tolerance=math.radians(5), target_tolerance=0.1,
                 target_hold_time=5.0, rear_offset=0.09):
        """
        waypoints: mutable (N, 2) array of world positions to follow.
        targets: positions to visit (x, y).
        is_narrow: callable (x, y) -> bool, true where turning is impossible.
        target_hold_time: seconds a target stays active after being reached;
            in that window a required turn in a narrow duct triggers reversing.
        """
        self.waypoints = waypoints
        self.targets = targets
        self.is_narrow = is_narrow
        self.linear_speed = linear_speed
        self.angular_speed = angular_speed
        self.distance_tolerance = distance_tolerance
        self.heading_tolerance = heading_tolerance
        self.target_tolerance = target_tolerance
        self.target_hold_time = target_hold_time
        self.rear_offset = rear_offset

        self.index = 0
        self._pending = [tuple(target) for target in targets]
        self.reversing = False
        self.in_narrow = False
        self._reached_at = None
        self._command = (0.0, 0.0)

    @property
    def targets_reached(self):
        return len(self.targets) - len(self._pending)

    @property
    def finished(self):
        return self.index >= len(self.waypoints)

    def update(self, x, y, yaw, now):
        """Return the (linear, angular) velocity command for the current pose."""
        if self.finished:
            return 0.0, 0.0
        self._command = self._step(x, y, yaw, now)
        return self._command

    def _step(self, x, y, yaw, now):
        goal_x, goal_y = self.waypoints[self.index]
        distance = math.hypot(goal_x - x, goal_y - y)
        heading_error = normalize_angle(math.atan2(goal_y - y, goal_x - x) - yaw)
        needs_turn = abs(heading_error) > self.heading_tolerance

        self._update_target(x, y, now)
        self.in_narrow = self.is_narrow(x, y)
        if self._reached_at is not None and needs_turn and self.in_narrow:
            self.reversing = True

        if distance < self.distance_tolerance:
            self.index += 1
            # Keep moving through intermediate waypoints, stop at the last one.
            return (0.0, 0.0) if self.finished else self._command
        if self.reversing:
            return self._reverse(x, y, yaw, goal_x, goal_y)
        if needs_turn:
            return 0.0, math.copysign(self.angular_speed, heading_error)
        return self.linear_speed, 0.0

    def _update_target(self, x, y, now):
        if self._reached_at is not None:
            if now - self._reached_at > self.target_hold_time:
                self._reached_at = None
        for target in self._pending:
            if math.dist((x, y), target) <= self.target_tolerance:
                self._reached_at = now
                self._pending.remove(target)
                break

    def _reverse(self, x, y, yaw, goal_x, goal_y):
        if not self.in_narrow:
            self.reversing = False
            return 0.0, 0.0
        # Steer from the rear of the robot, with its back towards the waypoint.
        rear_x = x - self.rear_offset * math.cos(yaw)
        rear_y = y - self.rear_offset * math.sin(yaw)
        error = normalize_angle(math.atan2(rear_y - goal_y, rear_x - goal_x) - yaw)
        if abs(error) > self.heading_tolerance:
            return 0.0, math.copysign(self.angular_speed, error)
        return -self.linear_speed, 0.0
