import math

from .base import FilterBase


class KalmanFilter(FilterBase):
    """
    Per-axis Kalman filter for roll and pitch estimation.

    State vector per axis: [angle, gyro_bias]
    - angle is integrated from gyro and corrected by the accelerometer.
    - gyro_bias is estimated and subtracted to remove drift.

    Tuning:
        q_angle   : process noise on angle (lower = trust gyro more)
        q_bias    : process noise on bias  (lower = bias changes slowly)
        r_measure : measurement noise      (higher = trust accel less)
    """

    def __init__(
        self,
        q_angle: float = 0.001,
        q_bias: float = 0.003,
        r_measure: float = 0.03,
    ):
        self.q_angle   = q_angle
        self.q_bias    = q_bias
        self.r_measure = r_measure
        self.reset()

    def _step(
        self,
        angle: float,
        bias: float,
        P: list,
        accel_angle: float,
        gyro_rate: float,
        dt: float,
    ) -> tuple:
        # --- predict ---
        angle += (gyro_rate - bias) * dt

        P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + self.q_angle)
        P[0][1] -= dt * P[1][1]
        P[1][0] -= dt * P[1][1]
        P[1][1] += self.q_bias * dt

        # --- update ---
        S  = P[0][0] + self.r_measure
        K0 = P[0][0] / S
        K1 = P[1][0] / S

        y      = accel_angle - angle
        angle += K0 * y
        bias  += K1 * y

        p00, p01 = P[0][0], P[0][1]
        P[0][0] -= K0 * p00
        P[0][1] -= K0 * p01
        P[1][0] -= K1 * p00
        P[1][1] -= K1 * p01

        return angle, bias, P

    def update(self, accel: tuple, gyro: tuple, dt: float) -> tuple:
        ax, ay, az = accel
        gx, gy, _ = gyro

        accel_roll  = math.degrees(math.atan2(ay, az))
        accel_pitch = math.degrees(math.atan2(-ax, math.sqrt(ay**2 + az**2)))

        self.roll,  self._roll_bias,  self._P_roll  = self._step(
            self.roll,  self._roll_bias,  self._P_roll,  accel_roll,  gx, dt)
        self.pitch, self._pitch_bias, self._P_pitch = self._step(
            self.pitch, self._pitch_bias, self._P_pitch, accel_pitch, gy, dt)

        return self.roll, self.pitch

    def reset(self) -> None:
        self.roll  = 0.0
        self.pitch = 0.0
        self._roll_bias  = 0.0
        self._pitch_bias = 0.0
        self._P_roll  = [[0.0, 0.0], [0.0, 0.0]]
        self._P_pitch = [[0.0, 0.0], [0.0, 0.0]]
