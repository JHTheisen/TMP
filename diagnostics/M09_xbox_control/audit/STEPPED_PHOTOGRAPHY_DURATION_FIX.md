# Stepped photography duration repair — November 12, 2026

The host previously used `max(1000, ceil(duration_seconds * 1000 / segments))`
for every waypoint. It did not consider displacement, speed, acceleration, or
the firmware's integer profile constraints. A 10-second request with eight
segments therefore sent 1250 ms for the recorded -1065-step yaw movement,
although its speed/acceleration lower bound is 1460 ms.

## Planning and protocol

`snapshotKeyframe()` now appends the planner version, each axis's speed and
acceleration limits, and the duration bounds to the existing stopped `SNAP`
response. Values come directly from `keyframeSpeed()`, `keyframeAcceleration()`
and `keyframe_math.h`. This is the only firmware behavior change. Admission,
all-axis validation, motor configuration, start order, limits and rejection
semantics are unchanged. Planner version 1 identifies the current `planAxis()`
semantics and must change if those semantics change.

`MotionCapabilities.from_snapshot()` requires those fields on the correlated
snapshot used for photo preparation. Old/unknown firmware fails with an update
message before RETURN A or a photo move. Smooth playback and standalone RETURN A
do not require these new fields.

`SteppedPlayback.plan()` evaluates every rounded A-to-B segment before movement,
and again on the fresh stopped-A snapshot after a return. Interpolation still
rounds integer generated steps and ends exactly at B. For absolute displacement
`d`, speed cap `v`, and acceleration cap `a`, the physical minimum is:

- `2 * sqrt(d/a)` when `d <= v*v/a`;
- `d/v + v/a` otherwise.

The largest axis minimum is rounded up to milliseconds. A feasible requested
segment duration is retained. When extension is needed, the search starts no
earlier than that minimum plus 0.5% (at least 2 ms), and no earlier than the
requested duration or firmware minimum. Candidate durations must also pass the
host model of the actual firmware planner: 20% initial ramp, integer acceleration,
rounded millihertz speed, step-interval limit and predicted-time tolerance. The
search checks integer milliseconds up to the reported maximum; it does not assume
feasibility is monotonic. Repeated segment displacements share a cached result.

The recorded `(-1065, +60, -625)` segment selects **1468 ms**. This is verified
against the real C++ planner and the simulated firmware command dispatcher. The
original 1250 ms command still rejects without starting any axis.

Some sparse moves have no valid profile at or above the requested duration.
For example, a one-step segment cannot satisfy the current timed planner's
step-resolution rule. Such a sequence is canceled before movement with an
explanation; changing motor limits, silently shortening time or bypassing firmware
validation is not part of this repair.

## Sequencing and failure handling

The dashboard, diagnostics and `PHOTO_TIMING` log event report requested motion
time, effective planned motion time, and planned time including settle/post-trigger
delays. Return-to-A travel and protocol/processing overhead are explicitly excluded.
Zero-distance waypoints contribute zero motor time, matching immediate firmware
completion, while retaining their photo delays.

The sequence remains: correlated PASS at the expected epoch and coordinates,
READY, settle delay, camera event, post-trigger delay, next waypoint. The camera
hook remains event/log only. STOP, latched abort and deliberate takeover continue
to discard pending photo work.

Previously a rejection called `_finish()` without the manual-rearm flag. Once
READY arrived, the retained centered-stick dwell allowed `session.arm()` to send
`JOG 0 0 0`. Photo failures now use the existing fresh-displacement/centered-dwell
rearm guard. The serial worker also drops queued motion when a photo operation
fails, preserving STOP/abort/status commands. No automatic retry is performed.

## Changed implementation functions

- `keyframe_planner.py`: capability parsing, physical minimum, exact profile
  feasibility model, bounded segment-duration selection.
- `stepped_playback.py`: `plan`, `segment_ms`, `timing_summary`, and optional
  waypoint index in `target`; existing trigger mechanism retained.
- `auto_control.py`: snapshot preparation, photo failure/timeout handling,
  `_prepare_photo_move`, `display_lines` and timing state.
- `control_worker.py`: `_receive` drops stale queued motion; `_service` logs timing.
- `operator_dashboard.py`: photo timing text in `draw`.
- `xbox_control.py`: generalize the existing rearm diagnostic message.
- `src/keyframe_motion.h`: capability metadata in `snapshotKeyframe` only.

Regression coverage includes the recorded rejection, each limiting axis, signs,
tiny/zero/sparse moves, exact rounded endpoints, timing reports, missing capabilities,
failure/rearm behavior, queued-motion removal and camera ordering. A compiled C++
oracle compares the Python feasibility predicate with `keyframe_math.h` across
360 boundary cases and 3000 deterministic randomized profiles.

A firmware upload is required to supply the new capabilities. This task builds
the firmware but does not upload it. Existing unrelated working-tree edits are
preserved. Hardware timing and physical camera operation are not tested here.

## Validation results

- All firmware tests in `tests/run_host_tests.ps1` passed, including the original
  rejection and the extended move through the real command dispatcher.
- Final Python regression run: **261 tests passed**, using
  `python -B -m unittest discover -s tests -p 'test_*.py' -v`.
  The initial run caught a changed celestial log message; its original wording
  was restored, the focused rerun passed, and the entire final suite passed.
- The C++ oracle agreed with the host on all **3360** boundary/random profiles.
- `python -m platformio run` built the ESP32 firmware successfully:
  33,332 bytes RAM and 368,773 bytes flash. No upload target was used.
- The photo timing panel was rendered and visually checked at the minimum
  820-by-620 window size; requested/effective/delay times and segment duration fit.
- `git diff --check` passed.
