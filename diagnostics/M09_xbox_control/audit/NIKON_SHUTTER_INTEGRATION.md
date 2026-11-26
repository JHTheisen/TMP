# Nikon Z6 stepped shutter integration — November 24, 2026

Implemented on `nikon-shutter-integration`, starting from `957a912`. Firmware,
motor planning, celestial GOTO/TRACK and main remain unchanged. No powered
gimbal run, camera command, exposure, driver change or installation was performed
for this integration.

## Existing hooks retained

`SteppedPlayback` already interpolated and planned all waypoints. `AutoSession`
already checked correlated KEYMOVE PASS, epoch and exact generated-step positions,
then firmware READY, before its configurable settling delay. `CameraTrigger`
already carried segment, epoch, position and request time. `ControlWorker`
previously consumed that event only for logging. Those checks and event fields
are retained. The existing post-trigger delay now starts after verified capture.

Celestial `CoordinateWorker.capture` / `begin_here` capture a boresight and time
for sky-coordinate conversion. They are not shutter callbacks. Celestial tracking
has no exposure-completion hook to connect in this phase and is unchanged.

## Implementation

- `auto_control.py`: new PHOTO_CAPTURE wait, matching-request completion callback,
  bounded camera deadline, existing STOP/rearm path on errors. READY alone, elapsed
  post delay, duplicate callbacks, and old/canceled requests cannot advance playback.
- `nikon_camera.py`: reusable Nikon adapter and single-flight asynchronous worker.
  Uses the already-verified `nikon_z6_test.py` remote command, device/serial checks,
  no-AF capture, unique output folder, and image/EXIF/transfer-event verification.
  A separate worker owns all camera subprocesses, Windows device discovery,
  image hashing, file polling and reports. It has no serial or motor dependency.
- `control_worker.py`: submit/poll/cancel only; camera failure cannot block serial
  servicing. Results are correlated by request identity. STOP, abort, telemetry
  loss, reset, takeover and shutdown invalidate pending photo work. A canceled
  operation must drain before another camera job is accepted; jobs are not queued
  or retried. Already-issued exposures may complete after cancellation.
- `xbox_control.py`: lazy camera worker for real stepped playback; executable,
  output and timeout options. Dry run creates no camera worker. Camera absence
  does not prevent manual control or celestial tracking.
- Dashboard: existing settling/after-photo fields reused; text reflects verified
  capture rather than an event-only hook. Timing totals exclude actual capture.

The standalone diagnostic only gains an optional discovery timeout and a
cancellation check immediately before shutter dispatch. Its existing capture
and verification mechanism is retained. Both diagnostic and adapter are needed
when copying this host software to another machine.

## Timing and completion

The user's accidental three-second camera release delay explains much of the
earlier 7.16-second test duration. It is a camera setting, not a performance defect.
No latency optimization, subtraction, exposure-setting change or compensation is
implemented. Python's configurable settling delay precedes camera dispatch.
Successful capture means the no-AF utility returned successfully and a newly
transferred image passed the diagnostic's checks. A timeout/error stops sequence
progress even if a photograph might already have been taken; inspect before retry.

## Physical testing still required

1. With safe travel, run a short multi-waypoint sequence and a visible settling
   delay. Confirm motors stop at each point, settling precedes shutter release,
   focus is not driven, and the next move starts only after image transfer and
   the configured post-capture pause. Include the final B endpoint.
2. Repeat using a longer timed exposure and Live View. Verify the camera's own
   release delay is independent and desktop preview resumes. Confirm chosen
   timeout accommodates exposure, camera delay and transfer.
3. During settling and during exposure, exercise STOP, deliberate joystick
   takeover, and B abort. Confirm no later photo/move occurs from a stale result;
   an already-issued exposure may finish. Check disconnect/transfer failure
   produces a stopped, canceled sequence with useful per-shot logs and no retry.

Software tests use fake camera results and simulated serial/SDL. They cannot
establish mechanical settling, focus behavior, USB reliability or real emergency
stop timing. The baseline one-shot test is reused; no repeated hardware diagnostic
captures were needed for implementation.

## Software validation

- All **276 Python tests passed** across the focused and remaining regression
  runs: 58 camera/stepped/serial-worker/auto-UI tests and 218 other host tests.
  The camera tests were rerun after correcting a test mock that had hidden the
  cancellation check under test. No production fix was needed for that failure.
- Coverage includes delayed capture with continuing STATUS/abort, no advancement
  on READY or elapsed post delay, capture failure/timeout, stale/duplicate results,
  canceled preflight, no overlapping jobs/retries, dry-run isolation and existing
  manual, smooth keyframe, celestial, encoder, raw-console and dashboard behavior.
- CLI camera timeout bounds passed. `git diff --check` passed.
- The photo panel was rendered and inspected at 820 × 620; evidence is
  `.pio/nikon-stepped-panel.png`. Remaining-regression output is
  `.pio/nikon-integration-remaining-tests.log` (218 tests, no failures/errors).
- Firmware and celestial source diffs are empty; no firmware build/upload was
  needed. `main` still points to `957a9126d2e444f561b05e8cf1fb292c2691149e`.
