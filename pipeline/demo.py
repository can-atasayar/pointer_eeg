"""
Pointing-EEG hardware demo.

IDLE  -> press SPACE once to start the whole session
ZERO  -> face forward, hold the sensor at neutral, press the button once to
         tare the heading: the direction the participant is facing becomes
         azimuth 0 for the rest of the session (let the filter settle for a
         few seconds before pressing — the magnetometer needs time to pull
         the heading in)

Then for N_TRIALS trials:
  PLAY_SOUND    -> a beep plays; it's just a cue meaning "you may point and
                   press the button now" (no spatial/localized audio yet)
  WAIT_POINT    -> press the hardware button while pointing; records
                   accel/gyro/mag and renders that single pointing direction
                   on a unit sphere (no baseline vector, no comparison — just
                   "where is the sensor pointed right now")
  WAIT_NEUTRAL  -> return the sensor to neutral, press the button again;
                   this only marks the end of the trial in the log; the
                   filter is NOT reset (nothing is plotted for this step)

The whole session is logged continuously (every sample, not just button
presses) to a CSV under pipeline/democheck/, so the pointing math can
actually be checked against the raw sensor trace afterward.

Run with the HUZZAH32 flashed with
hardware/adafruit_huzzah32/raw_sensor/raw_sensor.ino and connected over USB
serial.
"""
import queue
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import NamedTuple

import serial

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from audio.beep import BeepCue
from filter.mahoney9dof import Mahony9DOFFilter
from relay.relay import SensorSample, SerialRelay
from visualization.dome_view import SphericalDomeUI
from write.write import CsvWriter

SERIAL_PORT = "/dev/ttyUSB0"
BAUD_RATE = 115200
N_TRIALS = 3
BUTTON_DEBOUNCE_S = 0.15
BEEP_FREQ_HZ = 800.0
BEEP_DURATION_S = 0.2
BEEP_SAMPLE_RATE = 44100
DEMOCHECK_DIR = Path(__file__).resolve().parent / "democheck"


# One CSV row: every raw field the relay provides, plus the filter's outputs
# and the protocol phase. Built as a NamedTuple so write.CsvWriter can take
# its header straight from _fields.
DemoLogRow = NamedTuple("DemoLogRow", [
    *[(f, SensorSample.__annotations__[f]) for f in SensorSample._fields],
    ("mahony_roll", float), ("mahony_pitch", float), ("mahony_yaw", float),
    ("mahony_x", float), ("mahony_y", float), ("mahony_z", float),
    ("phase", str), ("button_press_event", int),
])


class SerialReader(threading.Thread):
    """Continuously reads SensorSamples from the relay (relay/relay.py) and
    feeds a running Mahony9DOFFilter (filter/mahoney9dof.py) — a full 3D
    orientation (quaternion), whose pointing_vector() is what drives the
    sphere plot.

    The magnetometer keeps yaw from drifting, so the filter runs
    continuously for the whole session and is never reset mid-session
    (a reset would snap the orientation to identity and the heading would
    swing back toward magnetic north for a few seconds). Instead, at the
    ZERO press, tare_heading() stores the participant's facing direction so
    pointing_vector() — and therefore the dome plot and the logged
    mahony_x/y/z — reports azimuth relative to it.

    Every processed sample is also written to a CSV log (see log_path) —
    raw accel/gyro/mag, the filter's outputs, and which protocol phase it
    belongs to — so the pointing math can be checked against the raw trace.
    """

    def __init__(self, port, baud, log_path):
        super().__init__(daemon=True)
        self.relay = SerialRelay(port, baud)
        self.mahony = Mahony9DOFFilter()
        self.phase = "idle"
        self.button_events = queue.Queue()
        self._last_t_us = None
        self._last_button = None
        self._last_press_at = 0.0
        self._stop_event = threading.Event()

        self.log_path = log_path
        self._writer = CsvWriter(str(log_path))

    def run(self):
        while not self._stop_event.is_set():
            try:
                sample = self.relay.read()
            except (serial.SerialException, TypeError, OSError):
                break  # port closed / device gone
            except ValueError:
                continue  # malformed or partial line

            if self._last_t_us is not None:
                dt = (sample.t_us - self._last_t_us) / 1e6
                if dt > 0:
                    roll, pitch, yaw = self.mahony.update(
                        sample.accel, sample.gyro, sample.mag, dt)
                    px, py, pz = self.mahony.pointing_vector()
                    is_press = self._check_button_edge(
                        sample, roll, pitch, yaw, (px, py, pz))
                    if not self._stop_event.is_set():
                        self._writer.write(DemoLogRow(
                            *sample, roll, pitch, yaw, px, py, pz,
                            self.phase, int(is_press)))
            self._last_t_us = sample.t_us

    def _check_button_edge(self, sample, roll, pitch, yaw, pointing_vec):
        pressed = sample.button_pressed
        was_pressed = bool(self._last_button)
        now = time.monotonic()
        is_press = pressed and not was_pressed and (now - self._last_press_at) > BUTTON_DEBOUNCE_S
        if is_press:
            self._last_press_at = now
            self.button_events.put({
                "t": now,
                "t_us": sample.t_us,
                "elapsed_s": sample.elapsed_s,
                "roll": roll,
                "pitch": pitch,
                "yaw": yaw,
                "pointing_vec": pointing_vec,
                "accel": sample.accel,
                "gyro": sample.gyro,
                "mag": sample.mag,
            })
        self._last_button = pressed
        return is_press

    def tare_heading(self):
        """Take the current heading as azimuth 0. Call while the sensor is
        held at the neutral position with the participant facing forward.
        Returns the reference heading in degrees."""
        return self.mahony.tare_heading()

    def stop(self):
        self._stop_event.set()
        self.relay.close()
        self.join(timeout=2.0)
        self._writer.close()


def wait_for(predicate, ui, poll_interval=0.05):
    while not predicate():
        if ui.closed:
            return False
        ui.pump(poll_interval)
    return True


def drain_events(reader):
    while not reader.button_events.empty():
        reader.button_events.get_nowait()


def wait_for_button(reader, ui):
    """Waits for the next button press, returns the recorded sample (or None if the window closed)."""
    if not wait_for(lambda: not reader.button_events.empty(), ui):
        return None
    return reader.button_events.get_nowait()


def main():
    DEMOCHECK_DIR.mkdir(parents=True, exist_ok=True)
    log_path = DEMOCHECK_DIR / f"run_{datetime.now():%Y%m%d_%H%M%S}.csv"

    print(f"Opening serial port {SERIAL_PORT} @ {BAUD_RATE}...")
    reader = SerialReader(SERIAL_PORT, BAUD_RATE, log_path)
    reader.start()
    print(f"Logging every sample to {log_path}")

    audio = BeepCue(BEEP_FREQ_HZ, BEEP_DURATION_S, BEEP_SAMPLE_RATE)
    beep = audio.make()
    ui = SphericalDomeUI(N_TRIALS)

    reader.phase = "idle"
    ui.set_status("Press SPACE to start")
    if not wait_for(lambda: ui.space_pressed, ui):
        reader.stop()
        return

    try:
        reader.phase = "zero"
        drain_events(reader)
        ui.set_status("Face forward, hold the sensor at neutral, wait a few seconds, then press the button to zero")
        if wait_for_button(reader, ui) is None:
            return
        heading_ref = reader.tare_heading()
        print(f"Heading tared: reference = {heading_ref:.1f}° (filter frame)")

        for trial in range(1, N_TRIALS + 1):
            reader.phase = f"trial{trial}_sound"
            ui.set_status(f"Trial {trial}/{N_TRIALS} — *beep* (you may point and press the button)")
            ui.pump(0.01)
            audio.play(beep)

            reader.phase = f"trial{trial}_point"
            drain_events(reader)
            ui.set_status(f"Trial {trial}/{N_TRIALS} — point, then press the button")
            point_sample = wait_for_button(reader, ui)
            if point_sample is None:
                return

            ui.show_trial_result(trial, point_sample)
            ui.set_status(f"Trial {trial}/{N_TRIALS} complete — showing result")
            ui.pump(0.5)

            reader.phase = f"trial{trial}_neutral"
            drain_events(reader)
            ui.set_status(f"Trial {trial}/{N_TRIALS} — return to neutral, then press the button")
            if wait_for_button(reader, ui) is None:
                return

        reader.phase = "done"
        ui.set_status(f"Demo complete ({N_TRIALS}/{N_TRIALS} trials). Close the window to exit.")
        while not ui.closed:
            ui.pump(0.1)
    finally:
        reader.stop()
        print(f"Session log saved to {log_path}")


if __name__ == "__main__":
    main()
