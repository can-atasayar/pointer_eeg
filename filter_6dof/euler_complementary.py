import math

from .base import FilterBase


class EulerComplementaryFilter(FilterBase):
    """
    Fast, no-quaternion 3D-orientation filter: tracks roll/pitch/yaw as
    Euler angles directly, using the correct nonlinear body-rate-to-Euler-
    rate kinematic equations (not naive independent-axis integration, which
    was the original bug this project had before MahonyFilter -- raw gyro
    rates aren't Euler angle rates except at zero tilt). Roll/pitch are then
    complementary-blended with the accelerometer, same idea as
    ComplementaryFilter, and composed into pointing_vector() via a proper
    rotation matrix.

    This is genuinely cheaper per step than MahonyFilter/MadgwickFilter (no
    quaternion normalization, no correction feedback loop) -- but it has a
    real, well-known failure mode quaternion filters don't: the kinematic
    equations divide by cos(pitch), which blows up as pitch approaches +/-90
    degrees (gimbal lock). A pointing device that tips substantially from
    vertical can actually reach that region, so this filter's yaw estimate
    should be treated as unreliable near there -- check the sign of
    cos(pitch) if that matters for your use case.

    Yaw has no accelerometer-derived reference (same reason as
    MahonyFilter/MadgwickFilter: gravity can't observe rotation about
    itself), so it drifts uncorrected regardless of which filter you use.
    """

    def __init__(self, alpha: float = 0.98):
        self.alpha = alpha
        self.reset()

    def reset(self) -> None:
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0

    def update(self, accel: tuple, gyro: tuple, dt: float) -> tuple:
        ax, ay, az = accel
        gx, gy, gz = (math.radians(g) for g in gyro)

        r = math.radians(self.roll)
        p = math.radians(self.pitch)
        cos_p = math.cos(p)
        if abs(cos_p) < 1e-3:
            cos_p = math.copysign(1e-3, cos_p) if cos_p != 0 else 1e-3
        tan_p = math.sin(p) / cos_p

        roll_rate = gx + gy * math.sin(r) * tan_p + gz * math.cos(r) * tan_p
        pitch_rate = gy * math.cos(r) - gz * math.sin(r)
        yaw_rate = (gy * math.sin(r) + gz * math.cos(r)) / cos_p

        roll_predicted = self.roll + math.degrees(roll_rate) * dt
        pitch_predicted = self.pitch + math.degrees(pitch_rate) * dt
        self.yaw += math.degrees(yaw_rate) * dt  # no accelerometer reference possible

        accel_roll = math.degrees(math.atan2(ay, az))
        accel_pitch = math.degrees(math.atan2(-ax, math.sqrt(ay ** 2 + az ** 2)))

        self.roll = self.alpha * roll_predicted + (1 - self.alpha) * accel_roll
        self.pitch = self.alpha * pitch_predicted + (1 - self.alpha) * accel_pitch

        return self.roll, self.pitch

    def pointing_vector(self) -> tuple:
        """World-frame unit vector the sensor's local +Z axis currently
        points along, composing roll/pitch/yaw via a proper rotation matrix
        R = Rz(yaw) @ Ry(pitch) @ Rx(roll) (not independent spherical
        coordinates -- see filter/mahony.py's docstring for why that's
        wrong for compound rotations)."""
        r = math.radians(self.roll)
        p = math.radians(self.pitch)
        y = math.radians(self.yaw)
        cr, sr = math.cos(r), math.sin(r)
        cp, sp = math.cos(p), math.sin(p)
        cy, sy = math.cos(y), math.sin(y)

        x = cy * sp * cr + sy * sr
        y_ = sy * sp * cr - cy * sr
        z = cp * cr
        return (x, y_, z)
