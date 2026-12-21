import numpy as np
import pytest
from pyAgxArm import AgxArmFactory, create_agx_arm_config

from piper_teleop.home import DEFAULT_HOME_RAD
from piper_teleop.servo import PERIOD, JointServo, pose_error


def make_servo():
    config = create_agx_arm_config(
        robot="piper_x", firmeware_version="v189", channel="can0"
    )
    arm = AgxArmFactory.create_arm(config)
    limits = np.array([config["joint_limits"][f"joint{i}"] for i in range(1, 7)])
    return JointServo(arm.fk, limits)


def test_local_ik():
    servo = make_servo()
    q = np.array([0.1, 0.7, -0.8, 0.1, 0.45, 0.1])
    goal = np.array(servo.fk(q.tolist()))
    goal[0] += 0.006
    velocity = np.zeros(6)
    for _ in range(300):
        candidate = servo.step(q, PERIOD, pose=goal)
        speed = (candidate - q) / PERIOD
        assert np.max(np.abs(speed)) <= 0.250001
        assert np.max(np.abs(speed - velocity)) <= 0.010001
        velocity, q = speed, candidate
    assert np.linalg.norm(pose_error(goal, np.array(servo.fk(q.tolist())))) < 0.0001


def test_home_and_reengage():
    servo = make_servo()
    home = np.array(DEFAULT_HOME_RAD)
    q = np.zeros(6)
    for _ in range(600):
        q = servo.step(q, PERIOD, home=home)
    np.testing.assert_allclose(q, home, atol=0.001)
    with pytest.raises(ValueError, match="tracking"):
        servo.step(np.zeros(6), PERIOD, home=home)
    servo.reset()
    measured = np.zeros(6)
    goal = np.array(servo.fk(measured.tolist()))
    np.testing.assert_allclose(servo.step(measured, PERIOD, pose=goal), measured)
    goal[0] += 0.1
    candidate = servo.step(measured, PERIOD, pose=goal)
    assert np.max(np.abs(candidate - measured)) <= 0.25 * PERIOD


def test_publish_skips_enable_and_expired_ticks():
    from unittest.mock import Mock

    from piper_teleop.robot import PiperRobot

    robot = PiperRobot.__new__(PiperRobot)
    robot.arm = Mock()
    robot.servo = make_servo()
    robot.joints = np.array(DEFAULT_HOME_RAD)
    robot.armed = False
    assert not robot.publish(PERIOD, expires=0, home=robot.joints)
    with pytest.raises(ValueError, match="Stale servo tick"):
        robot.publish(PERIOD, expires=0, home=robot.joints)
    robot.arm.move_js.assert_not_called()
    assert robot.publish(PERIOD, expires=float("inf"), home=robot.joints)
    robot.arm.move_js.assert_called_once_with(robot.joints.tolist())
