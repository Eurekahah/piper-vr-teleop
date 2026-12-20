import numpy as np

from piper_teleop.home import HomeReturn


def test_triple_click_and_cancel():
    h = HomeReturn(np.zeros(6))
    q = np.ones(6) * 0.1

    def update(t, grip):
        return h.update(
            {
                "received": t,
                "grip": grip,
                "a": False,
                "b": False,
                "position": np.zeros(3),
                "rotation": [0, 0, 0, 1],
            },
            t,
            q,
            0.01,
        )

    update(0, False)
    for t in (0.1, 0.3, 0.5):
        update(t, True)
        _, consume, _ = update(t + 0.1, False)
    assert consume and h.active
    cmd, consume, _ = update(0.7, False)
    assert consume and np.all(cmd < q)
    cmd, consume, _ = update(0.8, True)
    assert cmd is None and consume and not h.active


def test_loss_cancels():
    h = HomeReturn(np.zeros(6))
    h.active = True
    assert h.update(None, 1, np.ones(6), 0.01)[0] is None
    assert not h.active
