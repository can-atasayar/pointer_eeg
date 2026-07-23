import math

from .base import FilterBase


class MahonyFilter(FilterBase):

    def __init__(self, two_kp: float = 1.0, two_ki: float = 0.0):
        self.two_kp = two_kp
        self.two_ki = two_ki
        self.reset()

    def reset(self) -> None:
        self.q = [1.0, 0.0, 0.0, 0.0]  # w, x, y, z — identity orientation
        self._integral_fb = [0.0, 0.0, 0.0]

    def update(self, accel: tuple, gyro: tuple, dt: float) -> tuple:
        ax, ay, az = accel
        gx, gy, gz = (math.radians(g) for g in gyro)
        q0, q1, q2, q3 = self.q

        norm = math.sqrt(ax * ax + ay * ay + az * az)
        if norm > 1e-6:
            ax, ay, az = ax / norm, ay / norm, az / norm

            # estimated direction of gravity (world "up"), expressed in body frame
            halfvx = q1 * q3 - q0 * q2
            halfvy = q0 * q1 + q2 * q3
            halfvz = q0 * q0 - 0.5 + q3 * q3

            # error: cross product between measured and estimated gravity direction
            halfex = ay * halfvz - az * halfvy
            halfey = az * halfvx - ax * halfvz
            halfez = ax * halfvy - ay * halfvx

            if self.two_ki > 0:
                self._integral_fb[0] += self.two_ki * halfex * dt
                self._integral_fb[1] += self.two_ki * halfey * dt
                self._integral_fb[2] += self.two_ki * halfez * dt
                gx += self._integral_fb[0]
                gy += self._integral_fb[1]
                gz += self._integral_fb[2]

            gx += self.two_kp * halfex
            gy += self.two_kp * halfey
            gz += self.two_kp * halfez

        qa, qb, qc = q0, q1, q2
        q0 += 0.5 * dt * (-qb * gx - qc * gy - q3 * gz)
        q1 += 0.5 * dt * (qa * gx + qc * gz - q3 * gy)
        q2 += 0.5 * dt * (qa * gy - qb * gz + q3 * gx)
        q3 += 0.5 * dt * (qa * gz + qb * gy - qc * gx)

        norm = math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
        self.q = [q0 / norm, q1 / norm, q2 / norm, q3 / norm]

        return self._roll_pitch()

    def _roll_pitch(self) -> tuple:
        """(roll, pitch) in degrees, decoded from the quaternion -- same
        convention as KalmanFilter/ComplementaryFilter, for interface
        compatibility. Yaw isn't part of that contract, so it's only
        available via pointing_vector()."""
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
