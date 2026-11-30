"""Serial relay for the pointing-EEG demo.

Takes the sensor inputs, button input and time from the hardware over a
serial connection and converts each line into a SensorSample — a typed,
named-field record that the rest of the pipeline (the filters, the writer)
consumes instead of raw CSV strings.

Also derives a stopwatch (elapsed_s) off the device's own clock, zeroed on
the first sample this relay receives, so every row already carries "time
since sensing started" alongside the rest of the data.

Expects CSV lines shaped like hardware/adafruit_huzzah32/raw_sensor/raw_sensor.ino
emits: "t_us,ax,ay,az,gx,gy,gz,mx,my,mz,button"
"""

from typing import NamedTuple

import serial

from .base import RelayBase


class SensorSample(NamedTuple):
    """One decoded line from the hardware: raw sensors + button + timestamp."""

    t_us: int        # microseconds, from the device's free-running clock
    elapsed_s: float  # stopwatch: seconds since the first sample this relay read
    ax: float        # g
    ay: float
    az: float
    gx: float        # deg/s
    gy: float
    gz: float
    mx: float        # gauss
    my: float
    mz: float
    button_pressed: bool

    @property
    def accel(self) -> tuple:
        return (self.ax, self.ay, self.az)

    @property
    def gyro(self) -> tuple:
        return (self.gx, self.gy, self.gz)

    @property
    def mag(self) -> tuple:
        return (self.mx, self.my, self.mz)


class SerialRelay(RelayBase):

    def __init__(self, port: str, baudrate: int = 115200):
        self.port = port
        self.baudrate = baudrate
        self._serial = serial.Serial(port, baudrate, timeout=1)
        self._t0_us = None  # stopwatch zero point: t_us of the first sample read

    def read(self) -> SensorSample:
        line = self._serial.readline().decode("ascii", errors="ignore").strip()
        while not line or line.startswith("#") or line.startswith("t_us"):
            line = self._serial.readline().decode("ascii", errors="ignore").strip()
        return self._parse(line)

    def _parse(self, line: str) -> SensorSample:
        t_us, ax, ay, az, gx, gy, gz, mx, my, mz, button = line.split(",")
        t_us = int(t_us)
        if self._t0_us is None:
            self._t0_us = t_us
        # NOTE: t_us is the ESP32's micros(), a 32-bit counter that wraps every
        # ~71.6 min (2**32 us). Not handled here — fine for sessions well under
        # that, but if a session can run longer, elapsed_s will jump negative
        # at the wrap. Fix, if/when needed: track the previous raw t_us, and
        # whenever a new reading is smaller than the previous one, add 2**32
        # to a running offset before computing elapsed_s, so the wrap gets
        # absorbed instead of read as time going backward.
        return SensorSample(
            t_us=t_us,
            elapsed_s=(t_us - self._t0_us) / 1e6,
            ax=float(ax), ay=float(ay), az=float(az),
            gx=float(gx), gy=float(gy), gz=float(gz),
            mx=float(mx), my=float(my), mz=float(mz),
            # BUTTON_PIN is wired INPUT_PULLUP, so a LOW (0) reading means pressed
            button_pressed=(button.strip() == "0"),
        )

    def close(self) -> None:
        self._serial.close()
