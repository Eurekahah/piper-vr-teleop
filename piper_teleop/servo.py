"""Incremental joint servo using the SDK's calibrated flange convention."""

import numpy as np
from scipy.spatial.transform import Rotation

PERIOD = 1 / 200


def pose_error(goal, current):
    rotation = (
        Rotation.from_euler("xyz", goal[3:])
        * Rotation.from_euler("xyz", current[3:]).inv()
    )
    return np.concatenate((goal[:3] - current[:3], 0.15 * rotation.as_rotvec()))


class JointServo:
    def __init__(self, fk, limits):
        self.fk = fk
        self.lower, self.upper = limits.T
        self.reset()

    def reset(self):
        self.q = None
        self.velocity = np.zeros(6)

    def inverse_step(self, pose):
        current = np.asarray(self.fk(self.q.tolist()))
        error = pose_error(pose, current)
        # Saturate Cartesian residuals near unreachable poses and singularities.
        # Joint feedback error remains a separate hard stop.
        for segment, limit in ((error[:3], 0.02), (error[3:], 0.15 * 0.12)):
            segment *= min(1.0, limit / max(np.linalg.norm(segment), 1e-12))
        # Numerical spatial Jacobian keeps the model identical to firmware-specific SDK FK.
        jacobian = np.empty((6, 6))
        for index in range(6):
            perturbed = self.q.copy()
            perturbed[index] += 1e-5
            jacobian[:, index] = (
                pose_error(np.asarray(self.fk(perturbed.tolist())), current) / 1e-5
            )
        normal = jacobian.T @ jacobian + 0.008**2 * np.eye(6)
        return np.linalg.solve(normal, jacobian.T @ error)

    def step(self, measured, dt, *, pose=None, home=None):
        if (
            not np.isfinite(measured).all()
            or np.any(measured < self.lower - 0.02)
            or np.any(measured > self.upper + 0.02)
        ):
            raise ValueError("Invalid measured joints")
        if self.q is None:
            self.q = measured.copy()
            self.velocity.fill(0)
        if np.max(np.abs(self.q - measured)) > 0.05:
            raise ValueError("Joint tracking error. Release Grip and retry.")
        dt = min(dt, PERIOD)
        delta = self.inverse_step(pose) if home is None else home - self.q
        if not np.isfinite(delta).all():
            raise ValueError("Invalid joint target")
        # Slow down near the destination and ramp through reversals.
        acceleration = 2.0
        # Leave braking distance before the goal or a joint limit.
        delta = np.clip(
            delta,
            np.minimum(self.lower - self.q, 0.0),
            np.maximum(self.upper - self.q, 0.0),
        )
        braking_speed = np.sqrt(1.5 * acceleration * np.abs(delta))
        velocity = np.clip(delta * 30.0, -braking_speed, braking_speed)
        velocity *= min(1.0, 0.25 / max(1e-12, np.max(np.abs(velocity))))
        velocity = np.clip(
            velocity,
            self.velocity - acceleration * dt,
            self.velocity + acceleration * dt,
        )
        # Permit a small encoder offset beyond a limit only while moving inward.
        candidate = np.clip(
            self.q + velocity * dt,
            np.minimum(self.q, self.lower),
            np.maximum(self.q, self.upper),
        )
        if np.max(np.abs(candidate - measured)) > 0.05:
            raise ValueError("Joint tracking error. Release Grip and retry.")
        self.velocity = (candidate - self.q) / dt
        self.q = candidate
        return candidate.copy()
