"""Local Lite state shared with the training server. Only the engine writes."""
import json
import math
from pathlib import Path
import time
import uuid

from dashboard_server import ARM_NAMES, MODERN_NAMES


def differentiate(dt, previous, current):
    if not math.isfinite(dt) or dt <= 0 or previous.keys() != current.keys():
        return None
    return {name: (value - previous[name]) / dt for name, value in current.items()}


def read_stats(path):
    try:
        sample = json.loads(Path(path).read_text())
        age = 1000 * (time.monotonic() - sample.pop("observed"))
        sample["age_ms"] = math.ceil(age)
        if not 0 <= age <= 200:
            sample.update(ready=False, drive_still=False, arm_still=False, rtf=None)
        return sample
    except (OSError, ValueError, KeyError, TypeError, OverflowError, AttributeError):
        return dict(session="", seq=0, age_ms=0, ready=False, paused=False,
                    drive_still=False, arm_still=False, rtf=None)


class Observer:
    def __init__(self, arm, path):
        self.names = {"2027": MODERN_NAMES, "legacy": ARM_NAMES, "none": ()}[arm]
        self.path = Path(path)
        self.reset()

    def reset(self):
        self.session = uuid.uuid4().hex
        self.seq = 0
        self.last = self.start = self.rtf = None

    def update(self, stamp, twist, velocities, *, ready, paused=False):
        now = time.monotonic()
        if self.last is not None and stamp < self.last:
            self.reset()
            ready = False
        fresh = math.isfinite(stamp) and (self.last is None or stamp > self.last)
        if fresh and not paused:
            self.seq += 1
            self.last = stamp
            if self.start is None:
                self.start = now, stamp
            elapsed = now - self.start[0]
            if elapsed >= 1:
                self.rtf = (stamp - self.start[1]) / elapsed
                self.start = now, stamp
        else:
            ready = False
            self.rtf = self.start = None

        def finite(v):
            return type(v) in (int, float) and math.isfinite(v)

        motion = len(twist) == 3 and all(map(finite, twist))
        complete = all(finite(velocities.get(k)) for k in self.names)
        drive_still = motion and math.hypot(*twist[:2]) <= .02 and abs(twist[2]) <= .03
        arm_still = complete and all(
            abs(velocities[k]) <= (.002 if k == "J1" or k.endswith("_slide") else .02)
            for k in self.names
        )
        sample = dict(session=self.session, observed=now, seq=self.seq, paused=paused,
                      ready=bool(ready and motion and complete), drive_still=drive_still,
                      arm_still=arm_still, rtf=self.rtf)
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps(sample, allow_nan=False))
        tmp.replace(self.path)

    def read(self):
        return read_stats(self.path)
