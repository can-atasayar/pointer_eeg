"""Spherical 'dome' visualization for the pointing-EEG demo.

Contains no serial/filter/pipeline code — see relay/relay.py for the
SerialRelay whose SensorSample.button_pressed this UI is driven by.
"""
import math

import numpy as np
from matplotlib import pyplot as plt

from .base import DemoUIBase


def vec_to_az_el(vec):
    """(x,y,z) unit vector -> (azimuth, elevation) degrees, participant-relative:
    azimuth in [0, 360), 0 = away from you (+Y), 90 = right (+X), 270 = left
    (-X); elevation 90 = straight up."""
    x, y, z = vec
    az = math.degrees(math.atan2(x, y)) % 360
    el = math.degrees(math.asin(max(-1.0, min(1.0, z))))
    return az, el


class SphericalDomeUI(DemoUIBase):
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

    def __init__(self, n_trials: int):
        self.n_trials = n_trials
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
            f"Trial {trial_idx}/{self.n_trials} — pointing at az={az:.1f}°, el={el:.1f}°")
        self.fig.canvas.draw_idle()

    def pump(self, interval=0.05):
        plt.pause(interval)
