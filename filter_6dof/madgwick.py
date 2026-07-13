import math

from .base import FilterBase


class MadgwickFilter(FilterBase):
    """
    6-DOF (accelerometer + gyroscope) attitude estimator using a quaternion,
    with Madgwick's gradient-descent correction of the gyro-integrated
    orientation from the accelerometer's gravity reading.

    Same category of filter as MahonyFilter (quaternion AHRS, correctly
    composes compound rotations, no magnetometer so yaw still drifts
    uncorrected -- see MahonyFilter's docstring for why). The difference is
    the correction step: Madgwick computes a normalized gradient-descent
    step each update instead of Mahony's cross-product PI feedback, which
    costs more multiplications per sample. It isn't a "faster" alternative
    to Mahony -- it's the other well-known standard option, included for
    comparison.

    beta is the filter gain: higher trusts the accelerometer correction
    more (faster convergence, noisier), lower trusts the gyro more (smoother,
    slower to correct). 0.1 is the commonly-cited default from Madgwick's
    original implementation.
    """

    def __init__(self, beta: float = 0.1):
        self.beta = beta
        self.reset()

    def reset(self) -> None:
        self.q = [1.0, 0.0, 0.0, 0.0]  # w, x, y, z — identity orientation

    def update(self, accel: tuple, gyro: tuple, dt: float) -> tuple:
        ax, ay, az = accel
        gx, gy, gz = (math.radians(g) for g in gyro)
        q0, q1, q2, q3 = self.q

        qDot0 = 0.5 * (-q1 * gx - q2 * gy - q3 * gz)
        qDot1 = 0.5 * (q0 * gx + q2 * gz - q3 * gy)
        qDot2 = 0.5 * (q0 * gy - q1 * gz + q3 * gx)
        qDot3 = 0.5 * (q0 * gz + q1 * gy - q2 * gx)

        norm = math.sqrt(ax * ax + ay * ay + az * az)
        if norm > 1e-6:
            ax, ay, az = ax / norm, ay / norm, az / norm

            _2q0, _2q1, _2q2, _2q3 = 2 * q0, 2 * q1, 2 * q2, 2 * q3
            _4q0, _4q1, _4q2 = 4 * q0, 4 * q1, 4 * q2
            _8q1, _8q2 = 8 * q1, 8 * q2
            q0q0, q1q1, q2q2, q3q3 = q0 * q0, q1 * q1, q2 * q2, q3 * q3

            s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay
            s1 = (_4q1 * q3q3 - _2q3 * ax + 4 * q0q0 * q1 - _2q0 * ay
                  - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az)
            s2 = (4 * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay
                  - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az)
            s3 = 4 * q1q1 * q3 - _2q1 * ax + 4 * q2q2 * q3 - _2q2 * ay

            s_norm = math.sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3)
            if s_norm > 1e-9:
                s0, s1, s2, s3 = s0 / s_norm, s1 / s_norm, s2 / s_norm, s3 / s_norm
                qDot0 -= self.beta * s0
                qDot1 -= self.beta * s1
                qDot2 -= self.beta * s2
                qDot3 -= self.beta * s3

        q0 += qDot0 * dt
        q1 += qDot1 * dt
        q2 += qDot2 * dt
        q3 += qDot3 * dt

        norm = math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
        self.q = [q0 / norm, q1 / norm, q2 / norm, q3 / norm]

        return self._roll_pitch()

    def _roll_pitch(self) -> tuple:
        """(roll, pitch) in degrees, decoded from the quaternion -- same
        convention as the other filters, for interface compatibility. Yaw
        isn't part of that contract, so it's only available via
        pointing_vector()."""
        q0, q1, q2, q3 = self.q
        roll = math.degrees(math.atan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2)))
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q0 * q2 - q3 * q1)))))
        return roll, pitch

    def pointing_vector(self) -> tuple:
        """World-frame unit vector the sensor's local +Z axis currently points along."""
        q0, q1, q2, q3 = self.q
        x = 2 * (q1 * q3 + q0 * q2)
        y = 2 * (q2 * q3 - q0 * q1)
        z = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3
        return (x, y, z)
