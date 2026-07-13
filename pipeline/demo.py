"""
Pointing-EEG hardware demo.

IDLE -> press SPACE once to start the whole session, then for N_TRIALS trials:
  PLAY_SOUND -> a beep plays; it's just a cue meaning "you may point and
                press the button now" (no spatial/localized audio yet)
  WAIT_POINT -> press the hardware button while pointing; records accel/gyro
                and renders that single pointing direction on a unit sphere
                (no baseline, no comparison — just "where is the sensor
                pointed right now")

Run with the ESP32 flashed with hardware/arduino_esp32_demo/demo/demo.ino and
connected over USB serial.
"""
import math
import queue
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import wave
from pathlib import Path

import numpy as np
import serial
from matplotlib import pyplot as plt

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from filter.kalman import KalmanFilter

SERIAL_PORT = "/dev/ttyUSB0"
BAUD_RATE = 115200
N_TRIALS = 3
BUTTON_DEBOUNCE_S = 0.15
BEEP_FREQ_HZ = 800.0
BEEP_DURATION_S = 0.2
BEEP_SAMPLE_RATE = 44100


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
    """Continuously parses IMU/button lines and feeds a running Kalman filter."""

    def __init__(self, port, baud):
        super().__init__(daemon=True)
        self.ser = serial.Serial(port, baud, timeout=1)
        self.filter = KalmanFilter()
        self.button_events = queue.Queue()
        self._last_t_us = None
        self._last_button = None
        self._last_press_at = 0.0
        self._stop = threading.Event()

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
                    roll, pitch = self.filter.update((ax, ay, az), (gx, gy, gz), dt)
                    self._check_button_edge(button, roll, pitch, ax, ay, az, gx, gy, gz)
            self._last_t_us = t_us

    def _check_button_edge(self, button, roll, pitch, ax, ay, az, gx, gy, gz):
        pressed = button == 0  # INPUT_PULLUP: LOW while held
        was_pressed = self._last_button == 0
        now = time.monotonic()
        if pressed and not was_pressed and (now - self._last_press_at) > BUTTON_DEBOUNCE_S:
            self._last_press_at = now
            self.button_events.put({
                "t": now,
                "roll": roll,
                "pitch": pitch,
                "accel": (ax, ay, az),
                "gyro": (gx, gy, gz),
            })
        self._last_button = button

    def stop(self):
        self._stop.set()
        self.ser.close()


def az_el_to_vec(azimuth_deg, elevation_deg):
    az = math.radians(azimuth_deg)
    el = math.radians(elevation_deg)
    x = math.cos(el) * math.cos(az)
    y = math.cos(el) * math.sin(az)
    z = math.sin(el)
    return np.array([x, y, z])


class DemoUI:
    def __init__(self):
        self.fig = plt.figure(figsize=(7, 7))
        self.ax_text = self.fig.add_axes((0.05, 0.92, 0.9, 0.06))
        self.ax_text.axis("off")
        self.status_text = self.ax_text.text(
            0.5, 0.5, "", ha="center", va="center", fontsize=13, wrap=True)
        self.ax3d = self.fig.add_subplot(111, projection="3d")
        self.ax3d.set_position((0.1, 0.05, 0.8, 0.82))
        self.space_pressed = False
        self.closed = False
        self.fig.canvas.mpl_connect("key_press_event", self._on_key)
        self.fig.canvas.mpl_connect("close_event", self._on_close)
        self._draw_empty_sphere()

    def _on_key(self, event):
        if event.key == " ":
            self.space_pressed = True

    def _on_close(self, event):
        self.closed = True

    def set_status(self, text):
        self.status_text.set_text(text)
        self.fig.canvas.draw_idle()

    def _draw_empty_sphere(self):
        self.ax3d.clear()
        u = np.linspace(0, 2 * np.pi, 30)
        v = np.linspace(0, np.pi, 30)
        x = np.outer(np.cos(u), np.sin(v))
        y = np.outer(np.sin(u), np.sin(v))
        z = np.outer(np.ones_like(u), np.cos(v))
        self.ax3d.plot_wireframe(x, y, z, color="lightgray", linewidth=0.5, alpha=0.5)
        self.ax3d.set_xlim(-1, 1)
        self.ax3d.set_ylim(-1, 1)
        self.ax3d.set_zlim(-1, 1)
        self.ax3d.set_xlabel("X")
        self.ax3d.set_ylabel("Y")
        self.ax3d.set_zlabel("Z")

    def show_trial_result(self, trial_idx, point_sample):
        self._draw_empty_sphere()

        point_vec = az_el_to_vec(point_sample["roll"], point_sample["pitch"])
        self.ax3d.quiver(0, 0, 0, *point_vec, color="tab:red", linewidth=2)

        self.ax3d.set_title(
            f"Trial {trial_idx}/{N_TRIALS} — pointing at "
            f"az={point_sample['roll']:.1f}°, el={point_sample['pitch']:.1f}°")
        self.fig.canvas.draw_idle()

    def pump(self, interval=0.05):
        plt.pause(interval)


def wait_for(predicate, ui, poll_interval=0.05):
    while not predicate():
        if ui.closed:
            return False
        ui.pump(poll_interval)
    return True


def main():
    print(f"Opening serial port {SERIAL_PORT} @ {BAUD_RATE}...")
    reader = SerialReader(SERIAL_PORT, BAUD_RATE)
    reader.start()

    beep = make_beep()
    ui = DemoUI()

    ui.set_status("Press SPACE to start")
    if not wait_for(lambda: ui.space_pressed, ui):
        return

    try:
        for trial in range(1, N_TRIALS + 1):
            ui.set_status(f"Trial {trial}/{N_TRIALS} — *beep* (you may point and press the button)")
            ui.pump(0.01)
            play_beep(beep)

            # drain any stale button events before waiting for the pointing press
            while not reader.button_events.empty():
                reader.button_events.get_nowait()

            ui.set_status(f"Trial {trial}/{N_TRIALS} — point, then press the button")
            if not wait_for(lambda: not reader.button_events.empty(), ui):
                return
            point_sample = reader.button_events.get_nowait()

            ui.show_trial_result(trial, point_sample)
            ui.set_status(f"Trial {trial}/{N_TRIALS} complete — showing result")
            ui.pump(0.5)

        ui.set_status(f"Demo complete ({N_TRIALS}/{N_TRIALS} trials). Close the window to exit.")
        while not ui.closed:
            ui.pump(0.1)
    finally:
        reader.stop()


if __name__ == "__main__":
    main()
