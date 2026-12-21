"""Independent server timestamps bound incoming VR sample age."""

import time
from collections import deque

VR_TIMEOUT = 0.15
BEACON_PERIOD = 0.02


class SampleClock:
    def __init__(self):
        self.issued = deque(maxlen=32)

    def issue(self):
        stamp = time.monotonic()
        self.issued.append(stamp)
        return {"credit": stamp}

    def validate(self, sample, now):
        stamp = sample.get("credit")
        if stamp not in self.issued:
            raise ValueError("VR sample has no valid timestamp beacon")
        age = now - stamp
        if not 0 <= age <= VR_TIMEOUT:
            raise ValueError(f"VR sample age bound exceeded {age * 1000:.0f} ms")
        return stamp
