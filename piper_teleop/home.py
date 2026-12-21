"""Grip triple-click recognition and incremental joint-space return."""

import numpy as np

# AS2W PiperX default arm posture, from the adjacent repository.
DEFAULT_HOME_RAD = (0.0, 0.5, -0.5, 0.0, 0.0, 0.0)


class HomeReturn:
    def __init__(self, joint_target):
        self.target = np.asarray(joint_target, dtype=float)
        self.active = False
        self.pressed = False
        self.press_time = None
        self.first_time = None
        self.release_time = None
        self.count = 0
        self.ready = False
        self.origin = None
        self.rotation = None

    def reset(self):
        self.active = False
        self.ready = False
        self.pressed = False
        self.clear_clicks()

    def clear_clicks(self):
        self.count = 0
        self.press_time = self.first_time = self.release_time = None

    def update(self, frame, now, joints, dt):
        """Return (joint command, consume Grip, message)."""
        if (
            frame is None
            or now - frame["received"] > 0.15
            or (frame["a"] and frame["b"])
        ):
            self.reset()
            return None, False, None
        pressed = frame["grip"]
        if self.active:
            if pressed:
                self.reset()
                self.pressed = True
                return None, True, "Home cancelled. Release Grip."
            delta = self.target - joints
            if np.max(np.abs(delta)) < 0.008:
                self.reset()
                return None, True, "Home complete. Release then hold Grip."
            # Incremental target for the simulated arm. Hardware uses the joint servo.
            step = np.clip(delta, -0.25 * dt, 0.25 * dt)
            return joints + step, True, "Returning home"
        if not self.ready:
            self.pressed = pressed
            self.ready = not pressed
            return None, False, None
        if self.first_time is not None:
            moved = np.linalg.norm(frame["position"] - self.origin) > 0.035
            rotated = abs(np.dot(frame["rotation"], self.rotation)) < np.cos(
                np.deg2rad(15) / 2
            )
            expired = now - self.first_time > 0.9
            held = self.press_time is not None and now - self.press_time > 0.25
            gap = (
                not self.pressed
                and self.release_time is not None
                and now - self.release_time > 0.35
            )
            if moved or rotated or expired or held or gap:
                self.clear_clicks()
        if pressed and not self.pressed:
            if self.count == 0:
                self.first_time = now
                self.origin = frame["position"].copy()
                self.rotation = np.asarray(frame["rotation"]).copy()
            self.press_time = now
        elif not pressed and self.pressed and self.press_time is not None:
            self.count += 1
            self.press_time = None
            self.release_time = now
            if self.count == 3:
                self.clear_clicks()
                self.active = True
                self.pressed = False
                return None, True, "Returning home"
        self.pressed = pressed
        return None, False, None
