from abc import ABC, abstractmethod


class FilterBase(ABC):

    @abstractmethod
    def update(self, accel: tuple, gyro: tuple, dt: float) -> tuple:
        """
        accel : (ax, ay, az) in g
        gyro  : (gx, gy, gz) in deg/s
        dt    : time step in seconds
        returns: (roll, pitch) in degrees
        """

    @abstractmethod
    def reset(self) -> None:
        """Reset filter state to initial conditions."""
