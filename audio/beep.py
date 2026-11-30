"""Beep-cue audio playback for the pointing-EEG demo.

Plays a simple sine-wave tone as a "you may point now" cue. Not spatial or
localized — see the no-synthetic-ground-truth note in demo.py's docstring
for why no directional audio is rendered here yet.
"""
import math
import shutil
import subprocess
import tempfile
import wave
from pathlib import Path

import numpy as np

from .base import AudioCueBase

AUDIO_PLAYERS = ("paplay", "pw-play", "aplay")


class BeepCue(AudioCueBase):

    def __init__(self, freq_hz: float = 800.0, duration_s: float = 0.2, sample_rate: int = 44100):
        self.freq_hz = freq_hz
        self.duration_s = duration_s
        self.sample_rate = sample_rate

    def make(self):
        t = np.linspace(0, self.duration_s, int(self.sample_rate * self.duration_s), endpoint=False)
        tone = np.sin(2 * math.pi * self.freq_hz * t)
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
            wf.setframerate(self.sample_rate)
            wf.writeframes(samples.tobytes())
        return wav_path

    def play(self, cue) -> None:
        player = next((p for p in AUDIO_PLAYERS if shutil.which(p)), None)
        if player is None:
            print("No audio player (paplay/pw-play/aplay) found on PATH; skipping beep.")
            return
        try:
            subprocess.run([player, str(cue)], check=True,
                            stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        except subprocess.CalledProcessError as e:
            print(f"Beep playback via {player} failed: {e.stderr.decode(errors='ignore')}")
