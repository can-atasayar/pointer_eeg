from abc import ABC, abstractmethod


class AudioCueBase(ABC):

    @abstractmethod
    def __init__(self, freq_hz: float, duration_s: float, sample_rate: int):
        raise NotImplementedError

    @abstractmethod
    def make(self):
        raise NotImplementedError

    @abstractmethod
    def play(self, cue) -> None:
        raise NotImplementedError
