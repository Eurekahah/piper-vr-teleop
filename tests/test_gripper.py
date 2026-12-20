from piper_teleop.gripper import GripperControl


def test_trigger_rate_force_and_hold():
    g = GripperControl()
    f = {"trigger": 0.0, "stick": False, "grip": False}
    width, force = g.step(f, 0.04, 0.0, 0.01)
    assert width > 0.04
    f["trigger"] = 0.5
    width, force = g.step(f, 0.04, 0.0, 0.01)
    assert width < 0.04 and force > 1
    f.update(trigger=1.0, stick=True, grip=True)
    g.step(f, 0.04, 0.8, 0.01)
    assert g.held_travel == 1.0
    f.update(trigger=0.0, stick=False, grip=False)
    width, _ = g.step(f, 0.04, 0.0, 0.01)
    assert width < 0.04
    g.reset()
    assert g.held_travel is None
