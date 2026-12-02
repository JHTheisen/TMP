# ESP32 camera gimbal — dual AS5600 control

The ESP32 owns motor pulses, acceleration, braking, angular feedback, GOTO
acquisition and continuous tracking. Python owns Xbox input, the dashboard,
celestial calculations and target updates. Firmware entry point: `src/main.cpp`.
Host entry point: `xbox_control.py`. There is no automatic startup movement.

## Hardware

| Device | GPIO | Interface |
| --- | --- | --- |
| Yaw stepper | DIR32 / STEP33 | FastAccelStepper |
| Pitch stepper | DIR26 / STEP12 | FastAccelStepper |
| Carriage | DIR21 / STEP22 | FastAccelStepper |
| Yaw AS5600 | SDA18 / SCL19 | Wire, address 0x36 |
| Pitch AS5600 | SDA4 / SCL5 | Wire1, address 0x36 |

Both buses operate at 100 kHz. One acquisition task alternates read-only
STATUS/RAW_ANGLE transactions every 10 ms (approximately 20 ms per encoder).
Motor stepping remains independent of Python and I2C. Manual yaw retains its
existing -1 step mapping. Configured manual pitch and automatic angular control
use motor-to-encoder polarity composed with the signed encoder scale. Without
pitch geometry configured, manual pitch retains its legacy -1 recovery mapping.
Positive calibrated yaw is clockwise looking down on the mount; positive pitch
raises the camera. See the [rebuilt pitch direction checks](audit/PITCH_REMOUNT_20261111.md).

**Mounting matters:** the pitch encoder is before reduction. The operator-supplied
ratios are yaw +1 and pitch **+0.06666667** output turns per encoder turn (about 1:15).
On the rebuilt cradle, raising the camera increases raw pitch counts; the positive
scale makes measured pitch, configured manual motion and automatic correction up-positive.
These are configured in `Start_Gimbal.bat`; verify their direction signs on the
mount. No encoder ratio or direction is inferred from motor counts. See
[calibration](CELESTIAL.md). A shaft encoder measures
shaft motion, so downstream backlash, slip and flex cannot be observed by it.

## Run and build

Use Python 3.11+ and install `requirements.txt` into its environment. Run:

```powershell
python xbox_control.py --port COM9 --latitude 43.9425 --longitude -86.0394 --north-reference true --yaw-encoder-ratio 1 --pitch-encoder-ratio 0.06666667
```

Use your actual observing location. The existing `Start_Gimbal.bat` uses the
installed PlatformIO Python and `.pio/python_deps`; update its location if needed.
Serial is 115200 baud. `--dry-run` opens no serial port.

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" run
& tests/run_host_tests.ps1
```

The build pins Espressif32 7.0.1 and FastAccelStepper 1.2.7. Only Wire and
FastAccelStepper are firmware dependencies. `run` builds without uploading.

## Operator workflow

1. Launch `Start_Gimbal.bat` to apply its encoder ratios automatically (or use F2
   `ENCODER_CONFIG` if running without the ratio options). Align the camera to north
   and horizontal, then use **SET NORTH** and **SET LEVEL**. Both references are
   required for angular automatic control. Calibration commands never move motors.
2. Manual joystick control and carriage/keyframe motion remain available without
   calibrated encoders. Center sticks for 0.5 seconds to arm manual control.
3. Choose a celestial object (including Jupiter), enter manual RA/Dec, or use
   TRACK HERE to capture the current pointing. A successful GOTO transitions
   into continuous TRACK; this application has no separate GOTO-only UI action.
4. Use STOP to brake, or deliberate stick displacement to cancel an automatic
   operation and take over after the STOP/READY/centered-JOG handshake.

Xbox defaults: A/0 LEVEL, Y/3 NORTH, LB/4 capture A, RB/5 capture B, X/2 duration,
Home/10 play A to B, button 8 return A, button 9 increment, D-pad relative angles.
B/1 is immediate latched abort. Space/F12 STOP; F2 raw console; F3 freezes only
diagnostic displays. Window focus loss does not cancel autonomous operation.
Serial I/O, target calculation servicing and STATUS polling run on one dedicated
communications worker. SDL event waiting releases Python's interpreter lock;
event handling and drawing hold no communications lock. Windows Xbox B-abort and
thumbstick takeover are also polled through XInput without waiting for SDL.
Ordinary GUI pauses stop stale manual JOG, while healthy celestial updates continue.
The ESP32's 3000 ms celestial lease and the host's telemetry timeout remain active.
See [implementation, tests and physical checks](audit/PITCH_AND_GUI_TRACKING_FIX.md).
Mappings remain configurable through command-line options. Use `--dry-run` to
verify the indices, resting noise and command range without opening serial.

### Xbox manual tuning

`src/manual_control.h` defines the `MANUAL_YAW`, `MANUAL_PITCH` and `MANUAL_HEIGHT`
profiles. The height axis is called `carriage` in the firmware protocol. Edit the
profile fields and rebuild the firmware to tune each axis independently.

| Axis | `maxSpeedHz` (pulses/s) | `acceleration` (pulses/s²) | `deceleration` (pulses/s²) | `easingSteps` (pulses) |
| --- | ---: | ---: | ---: | ---: |
| Yaw | 3200 | 10500 | 14000 | 8 |
| Pitch | 3600 | 11000 | 15000 | 8 |
| Height | 2800 | 8000 | 11000 | 6 |

`acceleration` sets how quickly speed builds. `deceleration` applies when the
stick asks for a lower speed, on release, and before a reversal. `easingSteps`
softens the ramp near standstill. `MANUAL_REVERSAL_SETTLE_MS` sets the 20 ms pause
after the axis and its pulse queue stop. GOTO, celestial tracking and playback use
their own profiles. The 250 ms command watchdog and centered arming still apply.

The host targets a 10 ms JOG interval and sends starts, releases and direction
changes as soon as it samples them. `--yaw-deadband`, `--pitch-deadband` and
`--height-deadband` default to 0.10, 0.10 and 0.12. Increase the corresponding
value if a resting axis produces a nonzero command. `--deadband` overrides the
shared default and the automatic takeover threshold, which otherwise stays at
0.15. Per-axis flags take precedence for manual movement. `STICK_LINEAR_FRACTION`
in `xbox_control.py` sets the blend from quadratic (0) to linear (1). Use
`--speed-scale` to reduce all three manual speed ceilings from the host.

Dashboard yaw/pitch are calibrated encoder measurements. Raw shaft angles remain
in diagnostics. ROLL explicitly reads UNAVAILABLE: two axis encoders do not measure
roll. Calibration and feedback status remain live when diagnostics are frozen.

## Preserved motion and limits

Keyframes store generated yaw/pitch/carriage step counts and a boot/position epoch.
They are not absolute encoder poses. Normal STOP preserves captures; reboot or a
forced stop invalidates them. Continuous and stepped photo playback remain
implemented. Stepped playback captures Nikon Z6 photographs through
digiCamControl. Carriage is unhomed generated steps.

### Stepped photography

Open **Stepped photos** and select **Dry Run** to move the real gimbal without
the Nikon. Set **Simulated Exp.** to the time to wait per exposure. It defaults
to zero seconds. Each confirmed stop still uses the configured settle and
after-capture delays. The dashboard reports completed simulated photos and
firmware-reported waypoint movement time separately from the planned duration.
Playback returns to A if needed and finishes at B, just as in Camera mode.

Camera mode is selected by default. Changing the checkbox during playback
sends STOP and cancels that run. Wait for READY and press **START STEPPED**
again to use the selected mode. The command-line `--dry-run` still opens no
serial port and sends no movement.

Connect the original Nikon Z6 by USB. Use a timed shutter speed, RAW (NEF only),
one exposure per release, HDR off, and **Save to PC only** in digiCamControl.
Disable custom save prompts, original filenames, overwrite, thumbnail-only
downloads, and backups in the digiCamControl session used by the Nikon. Its
desktop Live View can remain open. Keep camera-body and digiCamControl shutter
controls idle during the run.

In **Stepped photos**, enter or browse to a **Photo Destination**. The panel
shows free space and runs a write probe. **Open Folder** opens that location in
Explorer. The selection is remembered in `photo_destination.json` under the
host log directory. Each run creates a timestamped folder with `IMG_0001.NEF`,
`IMG_0002.NEF`, and subsequent photos. The first filename gains a run suffix
if needed to distinguish it from digiCamControl's previous last-capture entry.
Each photo has a corresponding diagnostics
directory. `session.json` links to the host log, which has timestamped motion,
settling, and camera events. A lost destination stops the run.

**START STEPPED** checks the destination, digiCamControl's remote command
interface, and the selected Z6 before returning to A. It matches the Nikon's
Windows USB serial to a unique digiCamControl entry and selects and reads back
that entry when needed. Unrelated entries such as a WIA card reader are allowed.
The dashboard starts digiCamControl if needed. Enable **Use named pipe** under
**Settings > Remote control**. If an already-open instance reports `-` as its
last capture, wait for its capture to finish or close it and let the dashboard
start it. `-` can also mean that the application has just started.

At every confirmed waypoint the gimbal waits the **SETTLE DELAY**, then triggers
without autofocus once the previous shot is verified. The **AFTER EXPOSURE**
timer can start after a completed USB transfer and the appearance of the expected
fresh NEF, while disk saving and verification continue. Without that evidence,
the timer starts after full NEF verification. A new exposure waits for verification
and a matching last-capture response from digiCamControl. The host log includes
movement, settling, camera readiness waits, remote command time, USB transfer
time when logged by digiCamControl, file verification, post-shot delay and total
cycle time. It reports configured shutter speed and the exposure recorded in each
verified NEF's EXIF. Physical shutter and readout timestamps are unavailable.

The Nikon driver handles PTP capture-complete events internally. The stock
remote utility does not expose those events with a shot ID. Nikon publishes an
SDK for the Z6, which would need its own validated camera integration.
digiCamControl also supports shooting to card and downloading after a session.
That workflow leaves the dashboard without its per-waypoint NEF/readout evidence.
[Nikon SDK downloads](https://sdk.nikonimaging.com/apply/)
[digiCamControl card capture workflow](https://digicamcontrol.com/learn/usecases/multi)

Stock digiCamControl stages the camera transfer in its process temp folder
before copying the NEF to the destination. When the dashboard launches it, the
child process gets a `.digicamcontrol-temp` folder on the chosen volume. An
already-running instance keeps its existing temp location for its process
lifetime. The destination for the final NEFs is set for each capture.

STOP, Xbox B, stick takeover, and serial faults interrupt the sequence. An
issued shutter request may still finish. After cancellation, manual movement
waits for the outstanding shutter request to drain or time out. If completion
is unconfirmed, check that the Nikon shutter is idle before moving the sticks
and then centering for 0.5 seconds to rearm. Camera failures stop playback
without retry and leave the original error visible. Optional host arguments are
`--camera-exe <CameraControlRemoteCmd.exe>`, `--camera-output <directory>`, and
`--camera-timeout <seconds>` (120 by default, range 5–600 per shot). Preflight
uses the lower of this setting and 30 seconds.

See the [original integration and physical checks](audit/NIKON_SHUTTER_INTEGRATION.md),
[digiCamControl remote command documentation](https://digicamcontrol.com/learn/userguide/singlecmd),
[Nikon driver events](https://github.com/dukus/digiCamControl/blob/master/CameraControl.Devices/Nikon/NikonBase.cs#L2338-L2412),
and [digiCamControl's transfer and save path](https://github.com/dukus/digiCamControl/blob/master/CameraControl/MainWindow.xaml.cs#L476-L576).

LEVEL/NORTH return to the manually declared references. POSE/MOVE retain their
existing planning and guarded first precision moves. Celestial pointing limits
pitch to strictly within +/-75 degrees; LEVEL retains its +/-89 degree recovery
guard. Celestial yaw follows the shortest initial path and can track across
multiple revolutions; it has no cable-wrap or homing protection. POSE retains its
existing +/-185 degree continuous yaw envelope from the north reference.

See [celestial setup](CELESTIAL.md), [tracking control](CELESTIAL_TRACKING.md),
[target catalog](CELESTIAL_TARGETS.md), and [validation](VALIDATION.md).
