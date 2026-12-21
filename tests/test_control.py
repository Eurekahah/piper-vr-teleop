import time

import numpy as np

from piper_teleop.control import Controller


def frame(**kwargs):
    return dict(
        position=np.zeros(3),
        rotation=[0, 0, 0, 1],
        forward=[1, 0, 0],
        grip=False,
        a=False,
        b=False,
        trigger=0.0,
        stick=False,
        axis=0.0,
        received=time.monotonic(),
        **kwargs,
    )


def test_calibrate_and_clutch():
    c = Controller([-1] * 3, [1] * 3)
    pose = np.array([0.2, 0, 0.3, 0, 0, 0])
    f = frame()
    f["grip"] = True
    assert c.step(f, pose, 0, 0.01) is None
    f["grip"] = False
    f["stick"] = True
    assert c.step(f, pose, 0, 0.01) is None
    f["stick"] = False
    c.step(f, pose, 0, 0.01)
    f["grip"] = True
    target, _ = c.step(f, pose, 0, 0.01)
    np.testing.assert_allclose(target, pose)
    f["position"] = np.array([0.01, 0, 0])
    target, _ = c.step(f, pose, 0, 0.01)
    assert target[0] > pose[0]
    np.testing.assert_allclose(target[1:3], pose[1:3])
    assert c.step(None, pose, 0, 0.01) is None
    assert c.basis is None


def test_brief_tracking_loss_requires_release_but_preserves_heading():
    c = Controller([-1] * 3, [1] * 3)
    c.basis = np.eye(3)
    c.ready = True
    pose = np.array([0.2, 0, 0.3, 0, 0, 0])
    f = frame()
    f["grip"] = True
    assert c.step(f, pose, 0, 0.005) is not None
    lost = dict(f, lost=True, reason="grip pose missing")
    assert c.step(lost, pose, 0, 0.005) is None
    assert c.basis is not None
    assert c.step(f, pose, 0, 0.005) is None
    f["grip"] = False
    c.step(f, pose, 0, 0.005)
    f["grip"] = True
    target, _ = c.step(f, pose, 0, 0.005)
    np.testing.assert_allclose(target, pose)
    f["received"] -= 2
    assert c.step(f, pose, 0, 0.005) is None
    assert c.basis is None
