"""
Pointing-EEG hardware demo.

IDLE  -> press SPACE once to start the whole session
ZERO  -> hold the sensor at neutral, press the button once to reset the
         orientation filter (see SerialReader's docstring on why this is
         needed even with the Mahony filter)

Then for N_TRIALS trials:
  PLAY_SOUND    -> a beep plays; it's just a cue meaning "you may point and
                   press the button now" (no spatial/localized audio yet)
  WAIT_POINT    -> press the hardware button while pointing; records
                   accel/gyro and renders that single pointing direction on
                   a unit sphere (no baseline vector, no comparison — just
                   "where is the sensor pointed right now")
  WAIT_NEUTRAL  -> return the sensor to neutral, press the button again;
                   this resets the orientation filter for the next trial
                   (nothing is plotted for this step)

The whole session is logged continuously (every sample, not just button
presses) to a CSV under pipeline/democheck/, so the pointing math can
actually be checked against the raw sensor trace afterward.

Run with the ESP32 flashed with hardware/arduino_esp32_demo/demo/demo.ino and
connected over USB serial.
"""
import csv
import math
import queue
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import wave
from datetime import datetime
from pathlib import Path

import numpy as np
import serial
from matplotlib import pyplot as plt

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from filter_6dof.mahony import MahonyFilter

SERIAL_PORT = "/dev/ttyUSB0"
BAUD_RATE = 115200
N_TRIALS = 3
BUTTON_DEBOUNCE_S = 0.15
BEEP_FREQ_HZ = 800.0
BEEP_DURATION_S = 0.2
BEEP_SAMPLE_RATE = 44100
DEMOCHECK_DIR = Path(__file__).resolve().parent / "democheck"


AUDIO_PLAYERS = ("paplay", "pw-play", "aplay")


def make_beep():
    t = np.linspace(0, BEEP_DURATION_S, int(BEEP_SAMPLE_RATE * BEEP_DURATION_S), endpoint=False)
    tone = np.sin(2 * math.pi * BEEP_FREQ_HZ * t)
    fade = min(len(t) // 10, 200)
    envelope = np.ones_like(tone)
    if fade > 0:
        envelope[:fade] = np.linspace(0, 1, fade)
        envelope[-fade:] = np.linspace(1, 0, fade)
    samples = (tone * envelope * 32767).astype(np.int16)

    wav_path = Path(tempfile.gettempdir()) / "pointing_eeg_beep.wav"
    with wave.open(str(wav_path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(BEEP_SAMPLE_RATE)
        wf.writeframes(samples.tobytes())
    return wav_path


def play_beep(wav_path):
    player = next((p for p in AUDIO_PLAYERS if shutil.which(p)), None)
    if player is None:
        print("No audio player (paplay/pw-play/aplay) found on PATH; skipping beep.")
        return
    try:
        subprocess.run([player, str(wav_path)], check=True,
                        stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    except subprocess.CalledProcessError as e:
        print(f"Beep playback via {player} failed: {e.stderr.decode(errors='ignore')}")


class SerialReader(threading.Thread):
    """Continuously parses IMU/button lines and feeds a running MahonyFilter
    (filter/mahony.py) — a full 3D orientation (quaternion), whose
    pointing_vector() is what drives the sphere plot. Unlike three
    independent roll/pitch/yaw scalars, it correctly composes compound
    rotations (tip + turn), which is what the old az/el-from-separate-angles
    approach got wrong.

    Yaw (rotation about the vertical/gravity axis) still has no
    accelerometer-derived reference — gravity is invariant to rotation about
    itself — so it still drifts slowly with no correction. That's why the
    demo still asks for a second "return to neutral" button press each
    trial: it calls reset_orientation() to bound that drift to one trial's
    worth rather than letting it accumulate all session.

    Every processed sample is also written to a CSV log (see log_path) —
    raw accel/gyro, the filter's outputs, and which protocol phase it
    belongs to — so the pointing math can be checked against the raw trace.
    """

    def __init__(self, port, baud, log_path):
        super().__init__(daemon=True)
        self.ser = serial.Serial(port, baud, timeout=1)
        self.mahony = MahonyFilter()
        self.phase = "idle"
        self.button_events = queue.Queue()
        self._last_t_us = None
        self._last_button = None
        self._last_press_at = 0.0
        self._stop = threading.Event()

        self.log_path = log_path
        self._log_file = open(log_path, "w", newline="")
        self._log_writer = csv.writer(self._log_file)
        self._log_writer.writerow([
            "t_us", "ax", "ay", "az", "gx", "gy", "gz", "button",
            "mahony_roll", "mahony_pitch",
            "mahony_x", "mahony_y", "mahony_z",
            "phase", "button_press_event",
        ])

    def run(self):
        while not self._stop.is_set():
            try:
                line = self.ser.readline().decode("ascii", errors="ignore").strip()
            except serial.SerialException:
                break
            if not line or line.startswith("t_us"):
                continue
            parts = line.split(",")
            if len(parts) != 8:
                continue
            try:
                t_us, ax, ay, az, gx, gy, gz, button = (
                    int(parts[0]), *[float(p) for p in parts[1:7]], int(parts[7]),
                )
            except ValueError:
                continue

            if self._last_t_us is not None:
                dt = (t_us - self._last_t_us) / 1e6
                if dt > 0:
                    roll, pitch = self.mahony.update((ax, ay, az), (gx, gy, gz), dt)
                    px, py, pz = self.mahony.pointing_vector()
                    is_press = self._check_button_edge(
                        button, roll, pitch, (px, py, pz), ax, ay, az, gx, gy, gz)
                    self._log_writer.writerow([
                        t_us, ax, ay, az, gx, gy, gz, button,
                        roll, pitch, px, py, pz, self.phase, int(is_press),
                    ])
            self._last_t_us = t_us

    def _check_button_edge(self, button, roll, pitch, pointing_vec, ax, ay, az, gx, gy, gz):
        pressed = button == 0  # INPUT_PULLUP: LOW while held
        was_pressed = self._last_button == 0
        now = time.monotonic()
        is_press = pressed and not was_pressed and (now - self._last_press_at) > BUTTON_DEBOUNCE_S
        if is_press:
            self._last_press_at = now
            self.button_events.put({
                "t": now,
                "roll": roll,
                "pitch": pitch,
                "pointing_vec": pointing_vec,
                "accel": (ax, ay, az),
                "gyro": (gx, gy, gz),
            })
        self._last_button = button
        return is_press

    def reset_orientation(self):
        """Reset the filter. Call while the sensor is held at the neutral
        position to bound drift error to one trial's worth."""
        self.mahony.reset()

    def stop(self):
        self._stop.set()
        self.ser.close()
        self._log_file.close()


def vec_to_az_el(vec):
    """(x,y,z) unit vector -> (azimuth, elevation) degrees, participant-relative:
    azimuth in [0, 360), 0 = away from you (+Y), 90 = right (+X), 270 = left
    (-X); elevation 90 = straight up."""
    x, y, z = vec
    az = math.degrees(math.atan2(x, y)) % 360
    el = math.degrees(math.asin(max(-1.0, min(1.0, z))))
    return az, el


class DemoUI:
    """Spherical-coordinate 'dome' view, centered on the participant.

    This matches the project's own reference frame (design_requirements.xlsx):
    resting condition = 90° vertical = the pole/zenith of the coordinate
    system, and pointing angle is defined relative to the participant.

    - azimuth (theta, angle around the circle): 0/top = away from you (front),
      90/right = right, 180/bottom = toward you (behind), 270/left = left.
    - elevation (encoded as radius): +90° (zenith, straight up = the resting
      position) at the center, 0° (horizon, ear level — where most real
      sound sources will be) at the marked ring, down to -90° (nadir,
      straight down) at the rim. This is the standard physics convention
      (r = colatitude = 90 - elevation) so the full sphere is representable,
      not just above-horizon.

    A flat top-down projection like this has no camera angle to get
    ambiguous, unlike a 3D scene, and reads directly as (azimuth, elevation).
    """

    def __init__(self):
        self.fig = plt.figure(figsize=(6, 6.5))
        self.ax_text = self.fig.add_axes((0.05, 0.92, 0.9, 0.06))
        self.ax_text.axis("off")
        self.status_text = self.ax_text.text(
            0.5, 0.5, "", ha="center", va="center", fontsize=13, wrap=True)
        self.ax_polar = self.fig.add_subplot(111, projection="polar")
        self.ax_polar.set_position((0.1, 0.05, 0.8, 0.8))
        self.space_pressed = False
        self.closed = False
        self.fig.canvas.mpl_connect("key_press_event", self._on_key)
        self.fig.canvas.mpl_connect("close_event", self._on_close)
        self._draw_empty_dome()

    def _on_key(self, event):
        if event.key == " ":
            self.space_pressed = True

    def _on_close(self, event):
        self.closed = True

    def set_status(self, text):
        self.status_text.set_text(text)
        self.fig.canvas.draw_idle()

    def _draw_empty_dome(self):
        self.ax_polar.clear()
        self.ax_polar.set_theta_zero_location("N")  # azimuth 0 ("away") at the top
        self.ax_polar.set_theta_direction(-1)  # clockwise, so "right" lands on the right
        self.ax_polar.set_thetagrids(
            [0, 90, 180, 270],
            ["away (0°az)", "right (90°az)", "YOU (180°az)", "left (270°az)"])

        self.ax_polar.set_rlim(0, 180)
        # r = colatitude = 90 - elevation; label ticks with elevation, not r
        r_ticks = [0, 30, 60, 90, 120, 150, 180]
        el_labels = [f"{90 - r}°el" for r in r_ticks]
        el_labels[0] = "90°el (zenith / rest)"
        el_labels[3] = "0°el (horizon)"
        el_labels[6] = "-90°el (nadir)"
        self.ax_polar.set_rgrids(r_ticks, labels=el_labels, fontsize=8)
        self.ax_polar.grid(True, color="lightgray", alpha=0.5)

        # Highlight the horizon (elevation 0), since that's where real sound
        # sources will mostly sit.
        horizon = np.linspace(0, 2 * np.pi, 100)
        self.ax_polar.plot(horizon, [90] * len(horizon), color="steelblue", linewidth=1.2, alpha=0.7)

    def show_trial_result(self, trial_idx, point_sample):
        self._draw_empty_dome()

        az, el = vec_to_az_el(point_sample["pointing_vec"])
        theta = math.radians(az)
        r = 90 - el  # colatitude from zenith

        self.ax_polar.annotate(
            "", xy=(theta, r), xytext=(0, 0),
            arrowprops=dict(color="tab:red", width=2, headwidth=8))

        self.ax_polar.set_title(
            f"Trial {trial_idx}/{N_TRIALS} — pointing at az={az:.1f}°, el={el:.1f}°")
        self.fig.canvas.draw_idle()

    def pump(self, interval=0.05):
        plt.pause(interval)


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

    beep = make_beep()
    ui = DemoUI()

    reader.phase = "idle"
    ui.set_status("Press SPACE to start")
    if not wait_for(lambda: ui.space_pressed, ui):
        return

    try:
        reader.phase = "zero"
        drain_events(reader)
        ui.set_status("Hold the sensor at the neutral position, then press the button to zero")
        if wait_for_button(reader, ui) is None:
            return
        reader.reset_orientation()

        for trial in range(1, N_TRIALS + 1):
            reader.phase = f"trial{trial}_sound"
            ui.set_status(f"Trial {trial}/{N_TRIALS} — *beep* (you may point and press the button)")
            ui.pump(0.01)
            play_beep(beep)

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
            reader.reset_orientation()

        reader.phase = "done"
        ui.set_status(f"Demo complete ({N_TRIALS}/{N_TRIALS} trials). Close the window to exit.")
        while not ui.closed:
            ui.pump(0.1)
    finally:
        reader.stop()
        print(f"Session log saved to {log_path}")


if __name__ == "__main__":
    main()
