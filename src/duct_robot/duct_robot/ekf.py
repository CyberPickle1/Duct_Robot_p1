"""Extended Kalman filter fusing wheel speeds, an IMU and the duct walls."""

import math

import numpy as np

GRAVITY = 9.81
POSITION, ANGLES, BIAS = slice(0, 3), slice(3, 6), slice(6, 9)
YAW = 5


def rotation_matrix(roll, pitch, yaw):
    """Body to world rotation, applied as roll, then pitch, then yaw."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


class Ekf:
    """State: position (x, y, z), roll, pitch, yaw and the three gyro biases.

    The position is that of the point the robot turns about, so turning on the
    spot does not move it. Wheel speed and gyro drive the prediction. The
    accelerometer corrects roll and pitch, the turn rate of the wheels corrects
    the gyro bias, and wall points matched to the duct model correct x, y and all
    three angles. Nothing measures the height, so it slowly drifts.
    """

    def __init__(self, position, yaw=0.0, *, position_sigma=0.02, angle_sigma=0.03,
                 bias_sigma=0.02, gyro_noise=0.005, bias_walk=5e-4, forward_noise=0.02,
                 sideways_noise=0.005, turn_slip=0.02, accel_sigma=2.0,
                 wheel_turn_sigma=0.2, max_wheel_turn=0.15, wall_sigma=0.02, wall_gate=0.1):
        """
        gyro_noise, forward_noise, sideways_noise: standard deviations of the
            prediction after one second (rad, m, m).
        turn_slip: extra position noise per rad/s of turn rate.
        bias_walk: gyro bias drift after one second, rad/s, as in gazebo.xacro.
        accel_sigma: m/s^2, large because driving shakes the robot.
        max_wheel_turn: rad/s, faster turns of the wheels are not used.
        wall_sigma: m, per wall point. Larger than the sensor noise because
            neighbouring points share the same errors.
        wall_gate: m, wall points further than this from the model are ignored, with
            three standard deviations of the predicted distance added.
        """
        self.x = np.zeros(9)
        self.x[POSITION] = position
        self.x[YAW] = yaw
        self.P = np.diag([position_sigma ** 2] * 3 + [angle_sigma ** 2] * 2
                         + [(angle_sigma / 3) ** 2] + [bias_sigma ** 2] * 3)
        self.gyro_noise = gyro_noise
        self.bias_walk = bias_walk
        self.forward_noise = forward_noise
        self.sideways_noise = sideways_noise
        self.turn_slip = turn_slip
        self.accel_sigma = accel_sigma
        self.wheel_turn_sigma = wheel_turn_sigma
        self.max_wheel_turn = max_wheel_turn
        self.wall_sigma = wall_sigma
        self.wall_gate = wall_gate

    @property
    def position(self):
        return self.x[POSITION].copy()

    @property
    def rotation(self):
        return rotation_matrix(*self.x[ANGLES])

    def predict(self, speed, gyro, dt):
        """Move the state forward by dt with the wheel speed and the gyro rates."""
        roll, pitch, yaw = self.x[ANGLES]
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp, tp = math.cos(pitch), math.sin(pitch), math.tan(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)
        rate = np.asarray(gyro) - self.x[BIAS]
        rotation = self.rotation
        to_euler = np.array([[1.0, sr * tp, cr * tp], [0.0, cr, -sr], [0.0, sr / cp, cr / cp]])

        F = np.eye(9)
        F[POSITION, 4] = speed * dt * np.array([-cy * sp, -sy * sp, -cp])
        F[POSITION, 5] = speed * dt * np.array([-sy * cp, cy * cp, 0.0])
        swing = cr * rate[1] - sr * rate[2]
        lift = sr * rate[1] + cr * rate[2]
        F[ANGLES, 3] += dt * np.array([swing * tp, -lift, swing / cp])
        F[ANGLES, 4] += dt * np.array([lift / cp ** 2, 0.0, lift * tp / cp])
        F[ANGLES, BIAS] = -to_euler * dt

        self.x[POSITION] += rotation[:, 0] * speed * dt
        self.x[ANGLES] += to_euler @ rate * dt

        slip = self.turn_slip * abs(rate[2])
        body = np.array([self.forward_noise + slip, self.sideways_noise + slip,
                         self.sideways_noise])
        Q = np.zeros((9, 9))
        Q[POSITION, POSITION] = (rotation * body ** 2) @ rotation.T * dt
        Q[ANGLES, ANGLES] = np.eye(3) * self.gyro_noise ** 2 * dt
        Q[BIAS, BIAS] = np.eye(3) * self.bias_walk ** 2 * dt
        self.P = F @ self.P @ F.T + Q

    def update_gravity(self, acceleration, speed, gyro):
        """Correct roll and pitch with the direction of gravity."""
        roll, pitch, _ = self.x[ANGLES]
        cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
        rate = np.asarray(gyro) - self.x[BIAS]
        turning = np.array([0.0, rate[2] * speed, -rate[1] * speed])
        expected = GRAVITY * np.array([-sp, cp * sr, cp * cr]) + turning
        H = np.zeros((3, 9))
        H[:, 3] = GRAVITY * np.array([0.0, cp * cr, -cp * sr])
        H[:, 4] = GRAVITY * np.array([-cp, -sp * sr, -sp * cr])
        self._update(np.asarray(acceleration) - expected, H, self.accel_sigma)

    def update_standstill(self, gyro, sigma=0.02):
        """The robot is known to stand still, so the gyro only measures its bias."""
        H = np.zeros((3, 9))
        H[:, BIAS] = np.eye(3)
        self._update(np.asarray(gyro) - self.x[BIAS], H, sigma)

    def update_turn_rate(self, turn_rate, gyro):
        """Correct the gyro bias with the turn rate of the wheels.

        Only when driving almost straight: the wheels skid in turns and then
        report nearly twice the real turn rate.
        """
        if abs(turn_rate) > self.max_wheel_turn:
            return
        H = np.zeros((1, 9))
        H[0, 8] = 1.0
        residual = gyro[2] - turn_rate - self.x[8]
        self._update(np.array([residual]), H, self.wheel_turn_sigma)

    def update_walls(self, points, wall_map, pose=None):
        """Correct the pose so that wall points seen by the camera fit the model.

        points: (N, 3) in the robot frame. pose: state when they were measured, if
        that was earlier than now. Returns the number of points used.
        """
        x = self.x if pose is None else pose
        rotation = rotation_matrix(*x[ANGLES])
        turned = points @ rotation.T
        distance, normals = wall_map.match(turned[:, :2] + x[:2])
        H = np.zeros((len(distance), 9))
        H[:, :2] = normals
        # Turning about an axis moves a point by axis x point. The walls are upright, so
        # points at different heights also show whether the robot is tilted.
        axes = np.array([rotation[:, 0], [-math.sin(x[YAW]), math.cos(x[YAW]), 0.0],
                         [0.0, 0.0, 1.0]])
        for column, axis in zip((3, 4, 5), axes):
            H[:, column] = np.sum(np.cross(axis, turned)[:, :2] * normals, axis=1)
        # The less certain the pose, the further a point may be from its wall.
        spread = np.sqrt(np.sum(H @ self.P * H, axis=1))
        good = np.abs(distance) < self.wall_gate + 3.0 * spread
        if good.any():
            self._update(-distance[good], H[good], self.wall_sigma)
        return int(good.sum())

    def _update(self, residual, H, sigma):
        """Kalman update for measurements with independent, equal noise.

        Same result as the usual gain P H' (H P H' + R)^-1, but the matrix to solve
        stays 9 x 9 however many measurements there are.
        """
        information = H.T @ H / sigma ** 2
        self.P = np.linalg.solve(np.eye(9) + self.P @ information, self.P)
        self.P = (self.P + self.P.T) / 2
        self.x += self.P @ (H.T @ residual) / sigma ** 2
