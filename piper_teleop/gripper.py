"""Analog trigger mapped to closing speed and gripping force."""

import numpy as np


class GripperControl:
    def __init__(self, max_width=0.1):
        self.max_width = max_width
        self.force = 1.0
        self.held_travel = None
        self.stick_down = False

    def reset(self):
        self.stick_down = False
        self.held_travel = None

    def step(self, frame, measured, measured_force, dt):
        trigger = float(frame["trigger"])
        stick = frame["stick"]
        if stick and not self.stick_down and frame["grip"]:
            if self.held_travel is not None:
                self.held_travel = None
            elif abs(measured_force) >= 0.5 and trigger > 0.05:
                self.held_travel = trigger
        self.stick_down = stick
        travel = max(trigger, self.held_travel or 0.0)
        opening = travel <= 0.05
        # Two fingers in simulation, total aperture in the hardware SDK.
        speed = 0.20 if opening else 0.04 + 0.12 * travel
        requested = self.max_width if opening else 0.0
        target = float(
            np.clip(
                measured + np.clip(requested - measured, -speed * dt, speed * dt),
                0.0,
                self.max_width,
            )
        )
        # Hardware feedback reports 0–3 N; scale simulation's 1–10 N range.
        desired_force = 1.0 if opening else 1.0 + 2.0 * travel
        self.force += float(np.clip(desired_force - self.force, -3.0 * dt, 3.0 * dt))
        return target, self.force
