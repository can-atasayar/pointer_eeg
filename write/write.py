"""CSV writer for the pointing-EEG demo.

Takes everything from the relay (each SensorSample) and puts it into a CSV
file, with the field names from the sample itself as the header row — so
the columns always match whatever relay.SensorSample actually carries.
"""

import csv

from .base import WriterBase


class CsvWriter(WriterBase):

    def __init__(self, path: str):
        self.path = path
        self._file = open(path, "w", newline="")
        self._writer = csv.writer(self._file)
        self._header_written = False

    def write(self, sample: tuple) -> None:
        if not self._header_written:
            self._writer.writerow(sample._fields)
            self._header_written = True
        self._writer.writerow(sample)
        self._file.flush()

    def close(self) -> None:
        self._file.close()
