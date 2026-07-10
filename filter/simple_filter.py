import math

from .base import FilterBase


class ComplementaryFilter(FilterBase):
    """
    Fuses gyro integration with accelerometer-derived angles.
    alpha weights trust toward gyro (0.95–0.99); the remainder corrects drift
    using the accelerometer.
    """

    def __init__(self, alpha: float = 0.98):
        self.alpha = alpha
        self.roll = 0.0
        self.pitch = 0.0

    def update(self, accel: tuple, gyro: tuple, dt: float) -> tuple:
        ax, ay, az = accel
        gx, gy, _ = gyro

        accel_roll  = math.degrees(math.atan2(ay, az))
        accel_pitch = math.degrees(math.atan2(-ax, math.sqrt(ay**2 + az**2)))

        self.roll  = self.alpha * (self.roll  + gx * dt) + (1 - self.alpha) * accel_roll
        self.pitch = self.alpha * (self.pitch + gy * dt) + (1 - self.alpha) * accel_pitch

        return self.roll, self.pitch

    def reset(self) -> None:
        self.roll = 0.0
        self.pitch = 0.0
