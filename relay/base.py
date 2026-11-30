from abc import ABC, abstractmethod


class RelayBase(ABC):

    @abstractmethod
    def __init__(self, port: str, baudrate: int):
        raise NotImplementedError

    @abstractmethod
    def read(self):
        raise NotImplementedError

    @abstractmethod
    def close(self) -> None:
        raise NotImplementedError
