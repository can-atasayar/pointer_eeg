from abc import ABC, abstractmethod


class FilterBase(ABC):

    @abstractmethod
    def __init__(self, two_kp: float, two_ki: float):
        raise NotImplementedError

    def reset(self) -> None:
        raise NotImplementedError

    @abstractmethod
    def update(self, accel: tuple, gyro: tuple, dt: float) -> tuple:
        raise NotImplementedError

    @abstractmethod
    def reset(self) -> None:
        raise NotImplementedError

    @abstractmethod
    def _roll_pitch(self) -> tuple:
        raise NotImplementedError

    @abstractmethod
    def pointing_vector(self) -> tuple:
        raise NotImplementedError

    
