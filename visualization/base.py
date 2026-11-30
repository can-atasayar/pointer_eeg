from abc import ABC, abstractmethod


class DemoUIBase(ABC):

    @abstractmethod
    def __init__(self, n_trials: int):
        raise NotImplementedError

    @abstractmethod
    def set_status(self, text: str) -> None:
        raise NotImplementedError

    @abstractmethod
    def show_trial_result(self, trial_idx: int, point_sample: dict) -> None:
        raise NotImplementedError

    @abstractmethod
    def pump(self, interval: float = 0.05) -> None:
        raise NotImplementedError
