"""Still-photo waypoints and camera events; never generates motor pulses."""
from dataclasses import dataclass
import math
from keyframe_planner import segment_duration


PHOTO_PREFLIGHT_TIMEOUT = 30.0


@dataclass(frozen=True)
class PhotoSettings:
    segments: int = 8
    settle_seconds: float = 1.0
    post_seconds: float = 0.5
    dry_run: bool = False
    exposure_seconds: float = 0.0
    destination: str = ""

    def __post_init__(self):
        if isinstance(self.segments, bool) or not isinstance(self.segments, int) or not 1 <= self.segments <= 64:
            raise ValueError("Photo segments must be an integer from 1 to 64")
        for delay in (self.settle_seconds, self.post_seconds, self.exposure_seconds):
            if not math.isfinite(delay) or not 0 <= delay <= 60:
                raise ValueError("Photo delays must be between 0 and 60 seconds")


@dataclass(frozen=True)
class CameraTrigger:
    segment: int
    segments: int
    epoch: int
    steps: tuple
    requested_at: float
    move_started_at: float = 0.0
    movement_seconds: float = 0.0
    settling_seconds: float = 0.0
    camera_wait_seconds: float = 0.0


@dataclass(frozen=True)
class CameraPreflight:
    destination: str
    segments: int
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
        self.elapsed_motion_ms = 0
        self.timed_moves = 0
        self.camera_times = []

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
        if self.settings.dry_run:
            total += self.settings.segments * self.settings.exposure_seconds
            return (f"Requested {self.requested_seconds:g}s motion; effective {motion:.3f}s; "
                    f"with simulated photo delays {total:.3f}s (plus return/handshakes).")
        return (f"Requested {self.requested_seconds:g}s motion; effective {motion:.3f}s; "
                f"with photo delays {total:.3f}s (plus captures/return/handshakes).")

    def estimated_seconds(self):
        """Estimate the critical path through movement, exposure and the previous transfer."""
        if self.motion_ms is None:
            return None
        settle, post = self.settings.settle_seconds, self.settings.post_seconds
        if self.settings.dry_run:
            return self.motion_ms / 1000 + self.settings.segments * (settle + post + self.settings.exposure_seconds)
        if not self.camera_times:
            return None
        count = len(self.camera_times)
        release_avg = sum(release for release, _ in self.camera_times) / count
        finished_avg = sum(finished for _, finished in self.camera_times) / count
        motion_done = camera_done = 0.0
        previous = self.start.steps
        for index, duration in enumerate(self.durations):
            target = self.target(index + 1)
            move = duration / 1000 if target != previous else 0.0
            previous = target
            shutter = max(motion_done + move + settle, camera_done)
            release, finished = self.camera_times[index] if index < count else (release_avg, finished_avg)
            motion_done = shutter + release + post
            camera_done = shutter + finished
        return max(motion_done, camera_done)

    def record_arrival(self, elapsed_ms):
        try:
            elapsed = int(elapsed_ms)
            if elapsed < 0:
                raise ValueError
        except (TypeError, ValueError):
            pass  # An older result can confirm position without reporting elapsed time.
        else:
            self.elapsed_motion_ms += elapsed
            self.timed_moves += 1
        return (f"Firmware waypoint movement {self.elapsed_motion_ms / 1000:.3f}s "
                f"({self.timed_moves}/{self.index + 1} completed moves timed).") if self.timed_moves else ""

    def target(self, n=None):
        """Next absolute generated-step waypoint; the last is exactly B."""
        n, total = self.index + 1 if n is None else n, self.settings.segments
        def interpolate(a, b):
            delta = b - a
            amount = (abs(delta) * n * 2 + total) // (2 * total)
            return a + (amount if delta >= 0 else -amount)
        return tuple(interpolate(a, b) for a, b in zip(self.start.steps, self.end.steps))

    def trigger(self, now, **timing):
        self.index += 1
        return CameraTrigger(self.index, self.settings.segments, self.start.epoch,
                             self.last_target, now, **timing)

    @property
    def complete(self):
        return self.index == self.settings.segments
