import time

import numpy as np

from .servo import JointServo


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
        self.servo = JointServo(self.arm.fk, self.limits)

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
            elif (
                not -0.01
                <= now - message.timestamp
                < (0.05 if name in ("joints", "flange") else 0.25)
            ):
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

    def publish(self, dt, *, expires, pose=None, home=None):
        if not self.armed:
            self.arm_control()
            # Enabling can block. Re-read VR and joint feedback on the next tick.
            return False
        joints = self.servo.step(self.joints, dt, pose=pose, home=home)
        if time.monotonic() >= expires:
            raise ValueError("Stale servo tick. Release Grip and retry.")
        self.arm.move_js(joints.tolist())
        return True

    def command_gripper(self, width, force):
        self.gripper.move_gripper_m(float(width), force=float(force))

    def close(self):
        self.arm.disconnect()
