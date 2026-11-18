"""Host admission model for firmware keyframe_math.h planner version 1.

Limits come from the correlated stopped SNAP, never from host motor constants.
Firmware still independently validates all axes before starting any motor.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class MotionCapabilities:
    speeds: tuple
    accelerations: tuple
    min_ms: int
    max_ms: int

    @classmethod
    def from_snapshot(cls, fields):
        try:
            if fields["keymove_planner"] != "1":
                raise ValueError("unsupported planner")
            speeds = tuple(map(int, fields["keymove_speed_hz"].split("/")))
            accelerations = tuple(map(int, fields["keymove_accel"].split("/")))
            minimum, maximum = int(fields["keymove_min_ms"]), int(fields["keymove_max_ms"])
            if (len(speeds) != 3 or len(accelerations) != 3 or
                    any(not 1 <= v <= 2147483647 for v in speeds + accelerations) or
                    not 1 <= minimum <= maximum <= 60000):
                raise ValueError("invalid limits")
        except (KeyError, ValueError) as error:
            raise ValueError("Stepped photos need valid firmware planner v1 capabilities; update firmware and retry.") from error
        return cls(speeds, accelerations, minimum, maximum)


def minimum_seconds(distance, speed, acceleration):
    distance = abs(distance)
    return (2 * math.sqrt(distance / acceleration) if distance <= speed * speed / acceleration
            else distance / speed + speed / acceleration)


def axis_feasible(delta, ms, speed_cap, accel_cap, min_ms=1000, max_ms=60000):
    """Match planAxis, including C++ round (positive halves round upwards)."""
    if not -2147483648 <= delta <= 2147483647 or not min_ms <= ms <= max_ms:
        return False
    if speed_cap <= 0 or accel_cap <= 0:
        return False
    if delta == 0:
        return True
    distance, seconds = abs(delta), ms / 1000.0
    ramp = seconds * .2
    acceleration = min(accel_cap, math.ceil(distance / (ramp * (seconds - ramp))))
    discriminant = seconds * seconds - 4 * distance / acceleration
    if discriminant < 0:
        return False
    milli_hz = math.floor(2 * distance / (seconds + math.sqrt(discriminant)) * 1000 + .5)
    if not 1 <= milli_hz <= speed_cap * 1000:
        return False
    speed = milli_hz / 1000.0
    predicted = distance / speed + speed / acceleration
    return (1 / speed <= max(.25, seconds * .05) and
            abs(predicted - seconds) <= max(.02, seconds * .005))


def segment_duration(deltas, requested_ms, caps):
    if any(not -2147483648 <= d <= 2147483647 for d in deltas):
        raise ValueError("Photo segment has signed displacement overflow; recapture closer endpoints.")
    def feasible(ms):
        return all(axis_feasible(d, ms, s, a, caps.min_ms, caps.max_ms)
                   for d, s, a in zip(deltas, caps.speeds, caps.accelerations))

    requested_ms = max(caps.min_ms, requested_ms)
    minimum_ms = math.ceil(1000 * max(minimum_seconds(d, s, a)
                                    for d, s, a in zip(deltas, caps.speeds, caps.accelerations)))
    if requested_ms >= minimum_ms and feasible(requested_ms):
        return requested_ms
    # When extending, allow 0.5% (at least 2 ms) beyond the physical lower
    # bound for millisecond/rounded-profile tolerances. Still validate the
    # exact profile: sparse-step feasibility is NOT monotonic in duration.
    margin = max(2, math.ceil(minimum_ms * .005))
    for ms in range(max(requested_ms, minimum_ms + margin), caps.max_ms + 1):
        if feasible(ms):
            return ms
    raise ValueError(f"No common photo duration >= {requested_ms} ms for steps {deltas} "
                     f"within {caps.max_ms} ms and firmware step-resolution/profile limits; "
                     "use fewer waypoints, a shorter requested time, or closer endpoints.")
