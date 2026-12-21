import pytest

from piper_teleop.transport import SampleClock


def test_beacon_valid_for_multiple_samples_until_timeout():
    clock = SampleClock()
    first = clock.issue()
    second = clock.issue()
    assert clock.validate(first, first["credit"] + 0.01) == first["credit"]
    assert clock.validate(first, first["credit"] + 0.02) == first["credit"]
    with pytest.raises(ValueError, match="age bound"):
        clock.validate(first, first["credit"] + 0.2)
    with pytest.raises(ValueError, match="valid timestamp"):
        clock.validate({"credit": -1}, second["credit"])
    assert clock.validate(second, second["credit"] + 0.01) == second["credit"]
