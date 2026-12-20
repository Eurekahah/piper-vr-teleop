import time

import numpy as np
from scipy.spatial.transform import Rotation

# WebXR right/up/back -> robot right-handed forward/left/up.
BASIS = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]])


def limited(vector, length):
    norm = np.linalg.norm(vector)
    return vector * min(1.0, length / max(norm, 1e-12))


class Controller:
    def __init__(self, lower, upper, scale=0.5):
        self.lower = np.array(lower)
        self.upper = np.array(upper)
        self.scale = scale
        self.anchor = None
        self.ready = False
        self.target = None
        self.stopped = False
        self.basis = None
        self.stick_down = False
        self.next_scale = 0.0
        self.message = "Release Grip, point controller toward robot +X and press stick"

    def reject(self, message):
        self.anchor = None
        self.ready = False
        self.target = None
        self.message = message

    def calibrate(self, frame):
        forward = np.asarray(frame["forward"], dtype=float).copy()
        forward[1] = 0.0
        if np.linalg.norm(forward) < 0.2:
            self.message = "Point controller horizontally and press stick again"
            return
        forward /= np.linalg.norm(forward)
        up = np.array([0.0, 1.0, 0.0])
        self.basis = np.stack([forward, np.cross(up, forward), up])
        self.message = "Heading calibrated. Release then hold Grip."
        self.ready = False
        self.anchor = None

    def step(self, frame, actual, width, dt):
        if frame is None or time.monotonic() - frame["received"] > 0.15:
            self.anchor = None
            self.ready = False
            self.target = None
            self.basis = None
            self.stick_down = False
            self.message = "Tracking lost. Recalibrate heading."
            return None
        if frame["a"] and frame["b"]:
            self.stopped = True
        if self.stopped:
            self.message = "Stopped. Restart required."
            return None
        stick = frame.get("stick", False)
        rising = stick and not self.stick_down
        self.stick_down = stick
        if rising and not frame["grip"]:
            self.calibrate(frame)
            return None
        if self.basis is None:
            return None
        axis = frame.get("axis", 0.0)
        if (
            abs(axis) > 0.7
            and time.monotonic() >= self.next_scale
            and not frame["grip"]
        ):
            self.scale = float(
                np.clip(self.scale + (-0.1 if axis > 0 else 0.1), 0.1, 1.0)
            )
            self.next_scale = time.monotonic() + 0.3
            self.message = f"Translation scale {self.scale:.1f}"
        if not frame["grip"]:
            self.anchor = None
            self.ready = True
            self.target = None
            return None
        if not self.ready:
            return None
        p = self.basis @ frame["position"]
        r = Rotation.from_matrix(
            self.basis
            @ Rotation.from_quat(frame["rotation"]).as_matrix()
            @ self.basis.T
        )
        if self.anchor is None:
            if np.any(actual[:3] < self.lower) or np.any(actual[:3] > self.upper):
                self.reject(
                    "Current pose outside configured bounds. Reposition arm safely."
                )
                return None
            self.anchor = (p, r, actual.copy())
            self.target = actual.copy()
            self.message = "Following"
        p0, r0, pose0 = self.anchor
        goal = np.clip(pose0[:3] + self.scale * (p - p0), self.lower, self.upper)
        self.target[:3] += limited(goal - self.target[:3], 0.05 * dt)
        self.target[:3] = actual[:3] + limited(self.target[:3] - actual[:3], 0.015)
        base = Rotation.from_euler("xyz", pose0[3:])
        goal_r = r * r0.inv() * base
        prev = Rotation.from_euler("xyz", self.target[3:])
        self.target[3:] = (
            Rotation.from_rotvec(limited((goal_r * prev.inv()).as_rotvec(), 0.35 * dt))
            * prev
        ).as_euler("xyz")
        return self.target.copy(), width
