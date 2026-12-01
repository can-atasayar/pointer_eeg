"""9 DOF Mahony filter — accelerometer, gyroscope and magnetometer fusion.

Algorithm ported from filter/mahony_filter/mahony_filter.ino.
"""

import math

from .base import FilterBase


class Mahony9DOFFilter(FilterBase):

    def __init__(self, kp: float = 3.0, ki: float = 0.01,
                 kp_z: float = 0.5, ki_z: float = 0.0001):
        self.kp = kp
        self.ki = ki
        self.kp_z = kp_z      # separate yaw gains: the magnetometer is noisier
        self.ki_z = ki_z
        # heading reference (radians, same convention as the demo's azimuth:
        # atan2(x, y), clockwise from +Y). Kept outside reset() so resetting
        # the orientation doesn't lose the participant's "forward".
        self._heading_ref = 0.0
        self.reset()

    def reset(self) -> None:
        self.q = [1.0, 0.0, 0.0, 0.0]  # w, x, y, z — identity orientation
        self._integral_fb = [0.0, 0.0, 0.0]

    def tare_heading(self) -> float:
        """Take the current heading as 'forward' (azimuth 0).

        Call while the device is held in its neutral pose with the participant
        facing forward, after the filter has had time to converge. Uses the
        body +Y axis flattened onto the horizontal plane (not the pointing
        vector, which is vertical at rest and has no meaningful azimuth).
        Returns the stored reference in degrees, for logging.
        """
        q0, q1, q2, q3 = self.q
        fx = 2 * (q1 * q2 - q0 * q3)
        fy = 1 - 2 * (q1 * q1 + q3 * q3)
        self._heading_ref = math.atan2(fx, fy)
        return math.degrees(self._heading_ref)

    def update(self, accel: tuple, gyro: tuple, mag: tuple, dt: float) -> tuple:
        ax, ay, az = accel
        gx, gy, gz = (math.radians(g) for g in gyro)
        mx, my, mz = mag
        q0, q1, q2, q3 = self.q

        q0q0 = q0 * q0
        q0q1 = q0 * q1
        q0q2 = q0 * q2
        q0q3 = q0 * q3
        q1q1 = q1 * q1
        q1q2 = q1 * q2
        q1q3 = q1 * q3
        q2q2 = q2 * q2
        q2q3 = q2 * q3
        q3q3 = q3 * q3

        a_norm = math.sqrt(ax * ax + ay * ay + az * az)
        m_norm = math.sqrt(mx * mx + my * my + mz * mz)
        if a_norm > 1e-6 and m_norm > 1e-6:
            ax, ay, az = ax / a_norm, ay / a_norm, az / a_norm
            mx, my, mz = mx / m_norm, my / m_norm, mz / m_norm

            # measured magnetic field rotated into the world frame, then flattened
            # onto the horizontal plane to give the earth's reference direction
            hx = 2.0 * mx * (0.5 - q2q2 - q3q3) + 2.0 * my * (q1q2 - q0q3) + 2.0 * mz * (q1q3 + q0q2)
            hy = 2.0 * mx * (q1q2 + q0q3) + 2.0 * my * (0.5 - q1q1 - q3q3) + 2.0 * mz * (q2q3 - q0q1)
            bx = math.sqrt(hx * hx + hy * hy)
            bz = 2.0 * mx * (q1q3 - q0q2) + 2.0 * my * (q2q3 + q0q1) + 2.0 * mz * (0.5 - q1q1 - q2q2)

            # estimated direction of gravity and of the magnetic field, in body frame
            vx = 2.0 * (q1q3 - q0q2)
            vy = 2.0 * (q0q1 + q2q3)
            vz = q0q0 - q1q1 - q2q2 + q3q3
            wx = 2.0 * bx * (0.5 - q2q2 - q3q3) + 2.0 * bz * (q1q3 - q0q2)
            wy = 2.0 * bx * (q1q2 - q0q3) + 2.0 * bz * (q0q1 + q2q3)

            # error: cross product of measured and estimated gravity, plus the
            # magnetic cross product which only corrects heading
            ex = ay * vz - az * vy
            ey = az * vx - ax * vz
            ez = (ax * vy - ay * vx) + (mx * wy - my * wx)

            self._integral_fb[0] += ex * dt
            self._integral_fb[1] += ey * dt
            self._integral_fb[2] += ez * dt

            gx += self.kp * ex + self.ki * self._integral_fb[0]
            gy += self.kp * ey + self.ki * self._integral_fb[1]
            gz += self.kp_z * ez + self.ki_z * self._integral_fb[2]

        qa, qb, qc = q0, q1, q2
        q0 += 0.5 * dt * (-qb * gx - qc * gy - q3 * gz)
        q1 += 0.5 * dt * (qa * gx + qc * gz - q3 * gy)
        q2 += 0.5 * dt * (qa * gy - qb * gz + q3 * gx)
        q3 += 0.5 * dt * (qa * gz + qb * gy - qc * gx)

        norm = math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
        self.q = [q0 / norm, q1 / norm, q2 / norm, q3 / norm]

        return self._roll_pitch_yaw()

    def _roll_pitch(self) -> tuple:

        roll, pitch, _ = self._roll_pitch_yaw()
        return roll, pitch

    def _roll_pitch_yaw(self) -> tuple:

        q0, q1, q2, q3 = self.q
        roll = math.degrees(math.atan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2)))
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q0 * q2 - q3 * q1)))))
        yaw = math.degrees(math.atan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3)))
        return roll, pitch, yaw

    def pointing_vector(self) -> tuple:

        q0, q1, q2, q3 = self.q
        x = 2 * (q1 * q3 + q0 * q2)
        y = 2 * (q2 * q3 - q0 * q1)
        z = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3

        # rotate about the vertical so azimuth is relative to the tared heading:
        # azimuth a -> a - ref (elevation unchanged)
        c, s = math.cos(self._heading_ref), math.sin(self._heading_ref)
        return (x * c - y * s, x * s + y * c, z)
