"""Still-photo waypoints and camera events; never generates motor pulses."""
from dataclasses import dataclass
import math
from keyframe_planner import segment_duration


@dataclass(frozen=True)
class PhotoSettings:
    segments: int = 8
    settle_seconds: float = 1.0
    post_seconds: float = 0.5

    def __post_init__(self):
        if isinstance(self.segments, bool) or not isinstance(self.segments, int) or not 1 <= self.segments <= 64:
            raise ValueError("Photo segments must be an integer from 1 to 64")
        for delay in (self.settle_seconds, self.post_seconds):
            if not math.isfinite(delay) or not 0 <= delay <= 60:
                raise ValueError("Photo delays must be between 0 and 60 seconds")


@dataclass(frozen=True)
class CameraTrigger:
    segment: int
    segments: int
    epoch: int
    steps: tuple
    requested_at: float


class SteppedPlayback:
    def __init__(self, start, end, settings, duration_seconds):
        if start.epoch != end.epoch:
            raise ValueError("Photo keyframes must have the same capture epoch")
        self.start, self.end, self.settings = start, end, settings
        self.index = 0
        self.requested_seconds = duration_seconds
        self.requested_segment_ms = math.ceil(duration_seconds * 1000 / settings.segments)
        self.durations = None
        self.motion_ms = None

    def plan(self, capabilities):
        """Validate every rounded segment before the first photo movement."""
        durations, cache, motion_ms = [], {}, 0
        previous = self.start.steps
        for n in range(1, self.settings.segments + 1):
            target = self.target(n)
            delta = tuple(b - a for a, b in zip(previous, target))
            if delta not in cache:
                cache[delta] = segment_duration(delta, self.requested_segment_ms, capabilities)
            durations.append(cache[delta])
            # Firmware completes an all-zero KEYMOVE immediately. It still
            # participates in stop/settle/trigger ordering, but consumes no
            # planned motor time.
            if any(delta):
                motion_ms += cache[delta]
            previous = target
        self.durations = tuple(durations)
        self.motion_ms = motion_ms

    @property
    def segment_ms(self):
        return self.durations[self.index]

    def timing_summary(self):
        motion = self.motion_ms / 1000
        total = motion + self.settings.segments * (self.settings.settle_seconds + self.settings.post_seconds)
        return (f"Requested {self.requested_seconds:g}s motion; effective {motion:.3f}s; "
                f"with photo delays {total:.3f}s (plus captures/return/handshakes).")

    def target(self, n=None):
        """Next absolute generated-step waypoint; the last is exactly B."""
        n, total = self.index + 1 if n is None else n, self.settings.segments
        def interpolate(a, b):
            delta = b - a
            amount = (abs(delta) * n * 2 + total) // (2 * total)
            return a + (amount if delta >= 0 else -amount)
        return tuple(interpolate(a, b) for a, b in zip(self.start.steps, self.end.steps))

    def trigger(self, now):
        self.index += 1
        return CameraTrigger(self.index, self.settings.segments, self.start.epoch,
                             self.last_target, now)

    @property
    def complete(self):
        return self.index == self.settings.segments
