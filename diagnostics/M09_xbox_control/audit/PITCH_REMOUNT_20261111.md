# Pitch convention after cradle rebuild - 2026-11-11

## Cause and evidence

The launcher retained the previous assembly's `pitch_encoder_ratio=-0.06666667`.
With that configuration, the operator now confirms that physically raising the
lens makes `physical_pitch` **negative**, after leveling and SET LEVEL. Therefore
raw pitch counts increase when this rebuilt cradle rises. The signed ratio must
be **+0.06666667**, or about +24 output degrees per motor-shaft encoder turn.
The 15:1 reduction magnitude is unchanged. Which side of the cradle the motor
occupies is not inferred; the measured direction is sufficient.

The latest GOTO log is `logs/m09_20261111T181032.970347Z_37064_0.log`:

- Line 26: `ENCODER_CONFIG 360 -24.0000012`.
- Lines 162-165: SET LEVEL and reported zero; the log cannot establish physical horizontal.
- Lines 189-196: target +15.939819 degrees, negative pitch motor rate,
  `pitch_positive_step=-1`, initial pitch error 15.90466 degrees.
- Lines 200-247: pitch error decreases and reported pitch increases.
- Line 348: TRACK, target 15.95759 degrees, error 0.09041 degrees.
- Bus B remains available/valid with good magnet status and zero reported
  failures, including lines 177, 213, 245, 275 and 447.

The newer `m09_20261111T181541.764863Z_22276_0.log` records manual motion, not
celestial GOTO. Its lines 182-195 independently show negative motor travel
increasing reported pitch. Neither log measures physical elevation independently
of the shaft encoder. The operator's new raise-the-lens observation supplied the
missing physical sign before any production changes were made.

The old negative scale inverted the physical coordinate, but did not destabilize
the loop: firmware uses that scale sign for BOTH feedback and automatic direction.
It could therefore settle at reported +16 degrees while physically below level.
This is a coordinate-convention error after remounting, not evidence of failed
encoder communication. SET LEVEL changes the origin, not the slope/sign.

## Direction path

| Path | Actual implementation |
| --- | --- |
| Host geometry | `EncoderSetup` multiplies the configured ratio by 360 and sends `ENCODER_CONFIG`. |
| Feedback | `EncoderPosition` unwraps raw counts; `EncoderReference.angle()` computes `(ticks-zeroTicks)*scale/4096`. `physicalPitch()` returns that result directly. |
| Motor-to-encoder | `ENCODER_RAW_POSITIVE_STEP_SIGN[1]=+1`: positive FAS pitch travel increases raw counts. This relationship is preserved. |
| Automatic direction | `axisSlewStepSign(true)=rawMotorSign*sign(scale)`. Positive pitch error now commands positive FAS steps. Precision correction and response checks use the same sign. |
| Manual pitch | Stick-up normally becomes positive JOG pitch. `manualStepDirection()` now uses the configured pitch sign, so positive JOG raises the camera. |
| SET LEVEL / LEVEL | SET LEVEL captures current ticks without movement or a sign change. LEVEL targets zero using the shared automatic direction. |
| Celestial GOTO | Host target pitch is altitude minus optical pitch offset (zero in the log). Firmware uses target minus calibrated pitch. No host altitude negation is needed. |
| TRACK / TRACK HERE | TRACK uses the same direction for target-rate feedforward and residual correction. TRACK HERE converts calibrated pitch back to altitude by adding the optical offset. |

With the corrected scale: positive FAS steps -> increasing raw ticks -> increasing
reported pitch -> physical UP. Negative steps reverse all four relationships.
`runForward()` and DIR HIGH are motor-interface conventions, not intrinsically UP.

## Changes

- `Start_Gimbal.bat`: pitch ratio changed from negative to positive; yaw ratio unchanged.
- `src/main.cpp`: added `manualStepDirection()` to share the configured pitch
  direction with automatic control; updated mount comments. Yaw keeps its old
  manual mapping. Without configured pitch geometry, legacy manual recovery
  keeps its old mapping. Configured manual motion does not require fresh sensors
  or SET LEVEL, so sensor-independent recovery still works.
- `src/manual_control.h`: manual motor launch uses that helper.
- `src/pitch_direction_diagnostics.h`: diagnostic `step_dir` uses the same helper
  so the trace reports the actual commanded direction.
- Direction tests and launcher expectations updated; current setup documentation
  corrected and the historical direction audit marked as superseded for pitch.

No changes to motor wiring, GPIO polarity, raw motor-to-encoder sign, closed-loop
gains, stepping engine, yaw control, carriage control, or astronomical calculations.
Changing only the launcher would have left manual stick-up inverted because it
previously used a fixed -1 motor sign independently of encoder configuration.

## Validation

- Full `tests/run_host_tests.ps1 -SkipPython`: 165 C++ test invocations passed.
  Existing tests cover both scale signs, slew/precision GOTO, residual TRACK,
  stops, reversals, leases, sensors, yaw and carriage regressions.
- Eleven added direction scenarios cover old-mount manual directions, the
  convergent-but-physically-inverted remount reproduction, rebuilt manual in both
  directions, configured manual without feedback/reference, LEVEL from either
  side, SET LEVEL without movement/sign changes, and rising/falling TRACK
  feedforward. Physical plant directions are independent of controller signs.
- 103 Python tests passed across `test_encoder_setup`, `test_encoder_protocol`,
  `test_celestial_coordinates`, `test_celestial_control`, `test_auto_control`, and
  `test_xbox_control`.
- PlatformIO ESP32 build passed (Espressif32 7.0.1, FastAccelStepper 1.2.7).
  RAM 33,332 bytes; flash 368,569 bytes. The sandbox blocked the initial cache
  write; the approved retry compiled successfully using the existing toolchain.
- No firmware upload, live serial connection or motor commands were performed.
  Simulations verify software direction consistency, not real backlash or slip.

## Physical verification

1. Upload the rebuilt firmware, then relaunch with the updated `Start_Gimbal.bat`.
   Both updates are needed for manual and automatic agreement. Confirm the log
   shows `ENCODER_CONFIG 360 24.0000012` and telemetry `pitch_scale=24.0000012`.
2. Independently level the camera's optical axis, stop, and press SET LEVEL.
   Reported pitch should be approximately zero. Briefly jog stick-up a few
   degrees: the lens must rise and reported pitch must become positive. Jog
   below horizontal: reported pitch must become negative. Stop with Space/F12
   if physical direction disagrees.
3. Command LEVEL from a little above and below horizontal. Both should return
   physically to horizontal and reported pitch near zero (0.4-degree control
   tolerance). SET LEVEL itself must not move the camera.
4. Establish SET NORTH at the usual true-north reference, since launch reapplies
   geometry and clears both references. Select a celestial target with a modest
   positive altitude inside the existing travel limits. GOTO must end above
   horizontal at the displayed elevation, with decreasing pitch error.
5. Let GOTO enter TRACK. Confirm pitch error remains bounded and measured pitch
   follows the changing target in the same direction. Tracking may be too slow
   to judge visually over a few seconds; compare timestamped target/feedback
   telemetry. Recheck the direction observation after any later mechanical change.
