import time

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


class FeedbackUnavailable(RuntimeError):
    """Required CAN feedback has not arrived or has expired."""


class MockRobot:
    def __init__(self):
        self.pose = np.array([0.25, 0, 0.3, 0, 0, 0])
        self.width = 0.0
        self.joints = np.zeros(6)
        self.gripper_force = 0.0

    def read(self):
        return self.pose.copy(), self.joints.copy(), self.width

    def command(self, pose, width):
        self.pose = pose.copy()
        self.width = width

    def command_gripper(self, width, force):
        self.width = width
        self.gripper_force = force

    def command_joints(self, joints):
        self.joints = joints.copy()

    def close(self):
        pass


class PiperRobot:
    def __init__(self, channel, firmware="v189"):
        from pyAgxArm import AgxArmFactory, create_agx_arm_config

        config = create_agx_arm_config(
            robot="piper_x",
            firmeware_version=firmware,
            interface="socketcan",
            channel=channel,
        )
        self.limits = np.array(
            [config["joint_limits"][f"joint{i}"] for i in range(1, 7)]
        )
        self.arm = AgxArmFactory.create_arm(config)
        self.arm_status = 0
        self.gripper = self.arm.init_effector(self.arm.OPTIONS.EFFECTOR.AGX_GRIPPER)
        self.arm.connect()
        self.armed = False

    def read(self):
        pose = self.arm.get_flange_pose()
        joints = self.arm.get_joint_angles()
        grip = self.gripper.get_gripper_status()
        status = self.arm.get_arm_status()
        now = time.time()
        feedback = {"flange": pose, "joints": joints, "gripper": grip, "status": status}
        missing = []
        for name, message in feedback.items():
            if message is None:
                missing.append(f"{name}: missing")
            elif not -0.01 <= now - message.timestamp < 0.25:
                missing.append(f"{name}: age={now - message.timestamp:.3f}s")
        if missing:
            raise FeedbackUnavailable("CAN feedback unavailable: " + ", ".join(missing))
        self.arm_status = int(status.msg.arm_status)
        if self.arm_status not in (0, 2, 3, 4):
            raise RuntimeError(str(status.msg))
        if grip.msg.mode != "width":
            raise RuntimeError("Gripper not in width mode")
        self.joints = np.array(joints.msg)
        self.gripper_force = float(grip.msg.force)
        return np.array(pose.msg), self.joints.copy(), float(grip.msg.value)

    def arm_control(self):
        self.arm.set_speed_percent(5)
        deadline = time.monotonic() + 3
        while not self.arm.enable():
            if time.monotonic() > deadline:
                raise RuntimeError("Enable failed")
            time.sleep(0.05)
        self.armed = True

    def check_reachable(self, pose):
        """Local bounded IK check using official PiperX forward kinematics."""
        target_rotation = Rotation.from_euler("xyz", pose[3:])

        def residual(q):
            fk = np.asarray(self.arm.fk(q.tolist()))
            return np.r_[
                fk[:3] - pose[:3],
                0.15
                * (
                    target_rotation * Rotation.from_euler("xyz", fk[3:]).inv()
                ).as_rotvec(),
            ]

        lower, upper = self.limits.T
        seed = np.clip(self.joints, lower, upper)
        result = least_squares(
            residual,
            seed,
            bounds=(lower, upper),
            max_nfev=25,
            ftol=1e-5,
            xtol=1e-5,
            gtol=1e-6,
        )
        error = residual(result.x)
        if (
            np.linalg.norm(error[:3]) > 0.001
            or np.linalg.norm(error[3:]) > 0.15 * 0.015
        ):
            raise ValueError(
                "Target outside local IK limits. Release Grip and reposition."
            )
        if np.max(np.abs(result.x - self.joints)) > 0.25:
            raise ValueError("IK joint change too large. Release Grip and reposition.")

    def command(self, pose, width):
        self.check_reachable(pose)
        if not self.armed:
            self.arm_control()
        self.arm.move_p(pose.tolist())

    def command_gripper(self, width, force):
        self.gripper.move_gripper_m(float(width), force=float(force))

    def command_joints(self, joints):
        if not np.isfinite(joints).all():
            raise ValueError("Invalid home joint target")
        # A measured joint just outside its preset limit may only move inward.
        lower = np.minimum(self.limits[:, 0], self.joints)
        upper = np.maximum(self.limits[:, 1], self.joints)
        if np.any(joints < lower) or np.any(joints > upper):
            raise ValueError("Home step exceeds joint limits")
        if not self.armed:
            self.arm_control()
        self.arm.move_j(joints.tolist())

    def close(self):
        self.arm.disconnect()
