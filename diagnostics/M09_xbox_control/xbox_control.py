"""M09 host Xbox input. --dry-run never imports pyserial or opens a port."""
import argparse
import math
from pathlib import Path
import time
from session_log import SessionLog
from auto_control import AutoSession
from operator_dashboard import OperatorDashboard
from encoder_setup import EncoderSetup
from control_worker import ControlWorker
from nikon_camera import CameraWorker, NikonCamera
from photo_destination import PhotoDestination
from windows_controller import safety_reader

SEND_INTERVAL = 0.010
COMMAND_TIMEOUT = 0.250  # Same command lease as the firmware; a lapse needs a new arm.
TAKEOVER_DEADBAND = 0.15  # Deliberate override of an automatic operation.
YAW_DEADBAND = 0.10
PITCH_DEADBAND = 0.10
HEIGHT_DEADBAND = 0.12
STICK_LINEAR_FRACTION = 0.35  # 0 is quadratic fine control, 1 is linear.


class ExitHold:
    """Application exit only; the B-button motor abort remains immediate."""
    def __init__(self):
        self.started = None

    def press(self, now):
        if self.started is None:
            self.started = now

    def release(self):
        self.started = None

    def ready(self, now):
        return self.started is not None and now - self.started >= 2.0


def stick_command(value, deadband=YAW_DEADBAND, scale=1.0, invert=False):
    """Rescale the live stick outside its dead zone with a linear/quadratic curve."""
    if not math.isfinite(value):
        raise ValueError("Nonfinite joystick input")
    if abs(value) <= deadband:
        return 0
    magnitude = min(1.0, (abs(value) - deadband) / (1.0 - deadband))
    sign = -1 if value < 0 else 1
    if invert:
        sign = -sign
    response = magnitude * (STICK_LINEAR_FRACTION + (1 - STICK_LINEAR_FRACTION) * magnitude)
    return sign * round(1000 * scale * response)


class ManualSession:
    """Protocol state, independent of pygame/serial so faults can be tested offline."""
    def __init__(self):
        self.state = "idle"
        self.ready = False
        self.last_rx = 0.0
        self.transition_at = 0.0
        self.last_reason = ""
        self.firmware_phase = "UNKNOWN"
        self.sensor_fields = {}
        self.sensor_status_at = None
        self.encoder_fields = {}
        self.encoder_status_at = {}
        self.celestial_fields = {}
        self.celestial_status_at = None
        self.pending_stop = False
        self.readiness_note = "Waiting for firmware status."
        self.raw_mode = False
        self.auto_mode = False
        self.raw_text = ""
        self.raw_waiting = False
        self.last_raw_command = ""
        self.carriage_steps = None
        self.carriage_received_at = None

    def disarm(self, reason, request_stop=False):
        self.state = "idle"
        self.ready = False
        self.readiness_note = reason
        self.pending_stop = self.pending_stop or request_stop

    def receive(self, line, now):
        self.last_rx = now
        fields = dict(token.split("=", 1) for token in line.split() if "=" in token)
        if line.startswith(("MANUAL_STATE ", "POSE_STATE ", "KEYMOVE_STATE ",
                            "KEYFRAME_SNAPSHOT ", "KEYMOVE RESULT ")) and "carriage_steps" in fields:
            try:
                int(fields["carriage_steps"])
            except ValueError:
                pass
            else:
                self.carriage_steps = fields["carriage_steps"]
                self.carriage_received_at = now
        if line.startswith("ORIENTATION_STATE "):
            self.sensor_fields = fields
            self.sensor_status_at = now
        elif line.startswith("ENCODER_STATE ") and fields.get("bus") in ("A", "B"):
            self.encoder_fields[fields["bus"]] = fields
            self.encoder_status_at[fields["bus"]] = now
        elif line.startswith("CELESTIAL_STATE "):
            self.celestial_fields = fields
            self.celestial_status_at = now
        elif line.startswith("STATE "):
            self.firmware_phase = line.split()[1]
        if line.startswith("Reason:"):
            self.last_reason = line
        if line == "M09 ABORTED" or "FINAL RESULT: FAIL" in line:
            self.state = "fault"
            self.ready = False
            self.pending_stop = False
            self.readiness_note = self.last_reason or line
            return
        if line.startswith("MANUAL REJECTED:"):
            self.disarm(line + " Center sticks and rearm after READY.", request_stop=not self.raw_mode)
        elif line.startswith(("MANUAL STOPPED:", "OPERATION FAILED:")):
            self.disarm(line + " Rearm deliberately after READY.")
        elif line.startswith("M09_xbox_control:"):
            self.disarm("Firmware restarted; wait for READY and rearm.")
            self.sensor_fields = {}
            self.sensor_status_at = None
            self.encoder_fields = {}
            self.encoder_status_at = {}
            self.carriage_steps = self.carriage_received_at = None
            if self.raw_mode:
                self.raw_waiting = True
        if line.startswith("MANUAL READY:") and self.state == "arming":
            self.state = "active"
            self.firmware_phase = "MANUAL"
            self.readiness_note = "Manual control active."
        elif line == "M09 READY":
            if self.state in ("active", "arming"):
                self.disarm("Firmware left manual mode; center sticks and rearm.", request_stop=True)
            self.state = "idle"
            self.ready = True
            self.firmware_phase = "READY"
            if self.raw_mode:
                self.raw_waiting = False
                self.readiness_note = "Raw commands enabled; joystick JOG disabled. F2 exits without arming."
            elif self.auto_mode:
                self.readiness_note = "Automatic action active; sticks cancel and take over. Space/F12 stops."
            else:
                self.readiness_note = "Center sticks for 0.5 s to enable manual control."
        elif line == "M09 BUSY":
            self.ready = False
            if self.state in ("active", "arming"):
                self.disarm("Firmware unavailable; wait for READY and rearm.", request_stop=True)

    def diagnostic_lines(self, now):
        fields = self.sensor_fields
        age = "no report" if self.sensor_status_at is None else f"received {now - self.sensor_status_at:.1f} s ago"
        rows = [
            f"Firmware: {self.firmware_phase} | {self.readiness_note}",
            f"AS5600 orientation ({age}): available={fields.get('available', '?')}; "
            f"fresh={fields.get('fresh', '?')}; sample_age_ms={fields.get('age_ms', '?')}; has_sample={fields.get('has_sample', '?')}",
            f"Last measured heading={fields.get('heading', '?')} deg; physical pitch/{fields.get('pitch_axis', 'PITCH')}={fields.get('physical_pitch', '?')} deg; "
            f"north_set={fields.get('north_set', '?')}; level_set={fields.get('level_set', '?')}; roll=UNAVAILABLE",
        ]
        carriage_age = ("no report" if self.carriage_received_at is None else
                        f"received {now - self.carriage_received_at:.1f} s ago")
        rows.append(f"Current carriage_steps={self.carriage_steps if self.carriage_steps is not None else '?'} "
                    f"({carriage_age}; unhomed generated steps)")
        for bus in ("A", "B"):
            encoder = self.encoder_fields.get(bus, {})
            received = self.encoder_status_at.get(bus)
            age = "no report" if received is None else f"received {now - received:.1f} s ago"
            rows.append(f"AS5600 bus {bus} ({age}): available={encoder.get('available', '?')}; "
                        f"valid={encoder.get('valid', '?')}; raw={encoder.get('raw', '?')}; "
                        f"angle={encoder.get('angle_deg', '?')} deg; age_ms={encoder.get('age_ms', '?')}; "
                        f"status={encoder.get('status', '?')}; magnet_good={encoder.get('magnet_good', '?')}")
        if self.state == "active" and now - self.last_rx > 1.0:
            rows.append("Telemetry delayed; live joystick commands continue. Firmware still stops on command loss.")
        return rows

    def arm(self, now, centered):
        if self.raw_mode or self.auto_mode or self.state != "idle" or self.pending_stop or not self.ready or not centered:
            return False
        self.state = "arming"
        self.ready = False
        self.transition_at = now
        return True

    def stop(self, now):
        if self.state not in ("active", "arming"):
            return None
        self.state = "stopping"
        self.ready = False
        self.transition_at = now
        return b"STOP\n"

    def stop_raw(self, now):
        """Explicit cancellation, also valid while host is idle during POSE."""
        self.disarm("STOP sent; wait for firmware READY. Manual control stays disarmed.")
        self.pending_stop = False  # Caller sends STOP now; do not leave a deferred duplicate.
        self.raw_waiting = self.raw_mode
        self.transition_at = now
        return b"STOP\n"

    def enter_raw(self, now):
        self.raw_mode = True
        self.raw_text = ""
        return self.stop_raw(now)

    def leave_raw(self, now):
        self.raw_mode = False
        self.raw_text = ""
        return self.stop_raw(now)

    def submit_raw(self):
        """One deliberate line, never an automatically queued/retried command."""
        if not self.raw_mode:
            raise ValueError("Press F2 to enter raw-command mode.")
        if not self.raw_text.strip():
            raise ValueError("Empty command; type a command first.")
        if self.raw_waiting or self.pending_stop:
            raise ValueError("Waiting for READY after STOP; press Enter again when ready. Nothing queued.")
        command = self.raw_text
        self.disarm("Raw command sent; firmware decides admission. Joystick JOG remains disabled.")
        self.last_raw_command = command
        self.raw_text = ""
        return (command + "\n").encode("utf-8")

    def frame(self, now, yaw, pitch, carriage=0):
        if self.state in ("arming", "stopping") and now - self.transition_at > 4.0:
            self.disarm("Manual handshake/stop timed out; wait for READY and rearm.", request_stop=True)
        if self.pending_stop:
            self.pending_stop = False
            self.ready = False  # Require a READY received after this STOP.
            if self.raw_mode:
                self.raw_waiting = True
            return b"STOP\n"
        if self.raw_mode or self.auto_mode:
            return None
        if self.state == "arming":
            return b"JOG 0 0 0\n"
        if self.state == "active":
            return f"JOG {yaw} {pitch} {carriage}\n".encode("ascii")
        return None


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM9")
    parser.add_argument("--dry-run", action="store_true", help="show all raw axes and commands; no serial access")
    parser.add_argument("--log-dir", default=str(Path(__file__).resolve().parent / "logs"),
                        help="directory for a new timestamped diagnostic log each run")
    parser.add_argument("--camera-exe", help="path to digiCamControl CameraControlRemoteCmd.exe")
    parser.add_argument("--camera-output", help="override the saved photo destination (default: <log-dir>/nikon_photos)")
    parser.add_argument("--camera-timeout", type=float, default=120.0,
                        help="maximum camera preflight/capture/transfer wait in seconds; does not set exposure")
    parser.add_argument("--controller", type=int, default=0)
    parser.add_argument("--yaw-axis", type=int, default=0, help="left stick horizontal; verify with --dry-run")
    parser.add_argument("--pitch-axis", type=int, default=1, help="left stick vertical; verify with --dry-run")
    parser.add_argument("--carriage-axis", type=int, default=2, help="right stick horizontal; verify with --dry-run")
    parser.add_argument("--invert-carriage", action="store_true", help="legacy flag; current carriage mapping already applies inversion")
    parser.add_argument("--invert-yaw", action="store_true")
    parser.add_argument("--no-invert-pitch", action="store_true", help="default maps stick up (negative raw) to positive physical pitch")
    parser.add_argument("--deadband", type=float, help="override all stick dead zones and the automatic takeover threshold")
    parser.add_argument("--yaw-deadband", type=float, help="manual yaw dead zone, default 0.10")
    parser.add_argument("--pitch-deadband", type=float, help="manual pitch dead zone, default 0.10")
    parser.add_argument("--height-deadband", type=float, help="manual height dead zone, default 0.12")
    parser.add_argument("--speed-scale", type=float, default=1.0, help="fraction of manual speed ceilings, default 1.0; valid (0,1]")
    parser.add_argument("--latitude", help="celestial observer latitude in decimal degrees, north positive")
    parser.add_argument("--longitude", help="celestial observer longitude in decimal degrees, east positive")
    parser.add_argument("--elevation", default="0", help="celestial observer elevation in metres, default 0")
    parser.add_argument("--yaw-encoder-ratio", type=float, help="signed output yaw revolutions per encoder revolution; 1 for direct drive")
    parser.add_argument("--pitch-encoder-ratio", type=float, help="signed output pitch revolutions per encoder revolution; e.g. 0.06666667 for 1:15")
    parser.add_argument("--north-reference", choices=("true", "magnetic"), default="true", help="SET NORTH alignment method; magnetic requires declination")
    parser.add_argument("--magnetic-declination", help="configured true-minus-magnetic heading in degrees, east positive")
    parser.add_argument("--heading-offset", default="0", help="optical azimuth offset after manual north reference and declination, in degrees")
    parser.add_argument("--pitch-offset", default="0", help="optical altitude minus encoder pitch in degrees")
    for name, default in (("capture-a", 4), ("capture-b", 5), ("duration", 2),
                          ("play", 10), ("return-a", 8), ("increment", 9),
                          ("level", 0), ("north", 3)):
        parser.add_argument("--" + name + "-button", type=int, default=default,
                            help="pygame button index; confirm button/hat events with --dry-run")
    parser.add_argument("--move-hat", type=int, default=0, help="D-pad hat index; confirm with --dry-run")
    args = parser.parse_args(argv)
    if not math.isfinite(args.camera_timeout) or not 5 <= args.camera_timeout <= 600:
        parser.error("--camera-timeout must be between 5 and 600 seconds")
    ratios = (args.yaw_encoder_ratio, args.pitch_encoder_ratio)
    if any(value is not None for value in ratios) and any(
            value is None or not math.isfinite(value) or not 0 < abs(value) <= 1 for value in ratios):
        parser.error("supply both encoder ratios; each must be finite, nonzero, with magnitude <=1")
    for axis, default in (("yaw", YAW_DEADBAND), ("pitch", PITCH_DEADBAND), ("height", HEIGHT_DEADBAND)):
        name = f"{axis}_deadband"
        value = getattr(args, name)
        if value is None:
            value = default if args.deadband is None else args.deadband
        if not 0.05 <= value <= 0.5:
            parser.error(f"--{axis}-deadband must be between 0.05 and 0.5")
        setattr(args, name, value)
    if args.deadband is None:
        args.deadband = TAKEOVER_DEADBAND
    elif not 0.05 <= args.deadband <= 0.5:
        parser.error("--deadband must be between 0.05 and 0.5")
    if not 0 < args.speed_scale <= 1:
        parser.error("--speed-scale must be in (0,1]")
    if min(args.controller, args.yaw_axis, args.pitch_axis, args.carriage_axis) < 0 or len({args.yaw_axis, args.pitch_axis, args.carriage_axis}) != 3:
        parser.error("controller/axis indices must be nonnegative and yaw/pitch/carriage axes must differ")
    buttons = [getattr(args, name + "_button") for name in
               ("capture_a", "capture_b", "duration", "play", "return_a", "increment", "level", "north")]
    if min(buttons + [args.move_hat]) < 0 or len(set(buttons)) != len(buttons) or any(value == 1 for value in buttons):
        parser.error("motion buttons must be distinct, nonnegative, and must not replace B=1 abort")
    return args


def configure_celestial(args, auto):
    """Bad optional astronomy settings never prevent ordinary manual control."""
    from celestial_coordinates import Observer, HeadingReference
    try:
        if (args.latitude is None) != (args.longitude is None):
            raise ValueError("supply both --latitude and --longitude")
        reference = HeadingReference(
            None if args.magnetic_declination is None else float(args.magnetic_declination),
            float(args.heading_offset), float(args.pitch_offset), args.north_reference)
        observer = (None if args.latitude is None else
                    Observer(float(args.latitude), float(args.longitude), float(args.elevation)))
        auto.configure_celestial(observer, reference)
    except ValueError as error:
        auto.configure_celestial(None, HeadingReference())
        return "Celestial unavailable: " + str(error) + "; manual controls remain available."
    if observer is None:
        return "Celestial unavailable: configure --latitude and --longitude; manual controls remain available."
    return "Celestial: " + observer.describe() + " | " + reference.describe() + " | host system UTC; offline."


def main(argv=None):
    args = arguments(argv)
    log = SessionLog(args.log_dir, {**vars(args), "script": str(Path(__file__).resolve()),
                                   "command_interval_s": SEND_INTERVAL, "command_timeout_s": COMMAND_TIMEOUT})
    print(f"M09 diagnostic log: {log.path}" if log.path else "M09 diagnostic logging unavailable; see error above.")
    pygame = None
    port = None
    worker = None
    session = ManualSession()
    auto = AutoSession()
    auto.camera_timeout = args.camera_timeout
    encoder_setup = EncoderSetup() if args.dry_run else EncoderSetup(args.yaw_encoder_ratio, args.pitch_encoder_ratio)
    celestial_config = configure_celestial(args, auto)
    print(celestial_config)
    log.event("CELESTIAL_CONFIG", celestial_config)
    failed = False
    explicit_abort = False
    try:
        import pygame
        pygame.init()
        if args.controller >= pygame.joystick.get_count():
            raise RuntimeError("No selected controller; connect Xbox, then rerun")
        joystick = pygame.joystick.Joystick(args.controller)
        joystick.init()
        if max(args.yaw_axis, args.pitch_axis, args.carriage_axis) >= joystick.get_numaxes():
            raise RuntimeError("Selected axis unavailable; inspect with valid --yaw-axis/--pitch-axis/--carriage-axis indices")
        screen = pygame.display.set_mode((1100, 760), pygame.RESIZABLE)
        pygame.display.set_caption("M09 Gimbal Operator" + (" - DRY RUN (no serial)" if args.dry_run else ""))
        try:
            pygame._sdl2.Window.from_display_module().minimum_size = (820, 620)
        except (AttributeError, pygame.error):
            pass  # Older SDL builds still retain ordinary resizable window chrome.
        pygame.key.stop_text_input()  # Ordinary control keys are never command text.
        dashboard = OperatorDashboard(pygame, timing=log.timing, clock=time.monotonic)
        photo_destination = PhotoDestination(args.log_dir, args.camera_output)
        dashboard.photo_folder.value = photo_destination.initial
        dashboard.photo_folder.cursor = len(photo_destination.initial)
        if auto.celestial is not None:
            from celestial_targets import TargetPreview
            dashboard.target_preview = TargetPreview(auto.celestial.observer)
        lines = []
        if not args.dry_run:
            import serial
            # Opening this port may reset ESP32; manual control always needs arming.
            log.event("SERIAL", f"opening {args.port} baud=115200; opening may reset ESP32")
            port = serial.Serial(args.port, 115200, timeout=0, write_timeout=0.1)
            log.event("SERIAL", "opened")
        log.event("CONTROLLER", f"name={joystick.get_name()} axes={joystick.get_numaxes()}")
        def create_camera_worker():
            return CameraWorker(NikonCamera(photo_destination.default, executable=args.camera_exe,
                                            timeout=args.camera_timeout, host_log=log.path))
        worker = ControlWorker(port, session, auto, encoder_setup, log,
                               clock=time.monotonic,
                               safety_input=safety_reader(args.controller, args.deadband),
                               camera_factory=None if args.dry_run else create_camera_worker)
        def send(data, raw_command=False):
            # Age starts at this GUI input sample, not after potentially slow
            # command preparation/logging. Never relabel old input as fresh.
            worker.send(data, raw_command, created_at=now)
        lines = worker.lines
        now = time.monotonic()
        last_jog = None
        last_jog_directions = (0, 0, 0)
        next_send = now
        manual_deadbands = (args.yaw_deadband, args.pitch_deadband, args.height_deadband)
        centered_since = None
        running = True
        display_frozen = False
        diagnostic_snapshot = None
        response_snapshot = []
        held_buttons = set()
        exit_hold = ExitHold()
        hat_neutral = True
        input_notice = "LB/RB capture; Home plays; A = LEVEL; Y = calibrated NORTH."
        takeover = False
        failure_rearm = None
        celestial_last_status = None
        while running:
            loop_started = time.monotonic()
            now = time.monotonic()
            worker.synchronize()
            text_input = None
            event_started = time.monotonic()
            # pygame 2.6 event.get()/pump() hold the GIL in SDL_PumpEvents.
            # wait(timeout) releases it, including during Windows modal drags.
            # Collect the remaining events without entering a second modal pump.
            first_event = pygame.event.wait(1)
            events = ([first_event] if first_event.type != pygame.NOEVENT else [])
            events += pygame.event.get(pump=False)
            log.timing("pygame.event.get", time.monotonic() - event_started)
            now = time.monotonic()
            for event in events:
                if event.type == pygame.JOYDEVICEREMOVED and event.instance_id == joystick.get_instance_id():
                    raise RuntimeError("Xbox controller disconnected")
                if event.type == pygame.WINDOWFOCUSLOST:
                    log.event("INPUT", "window focus lost; controller mode unchanged")
                elif event.type == pygame.WINDOWFOCUSGAINED:
                    log.event("INPUT", "window focus gained; controller mode unchanged")
            ui_started = time.monotonic()
            ui_actions = dashboard.handle_events(events, session.raw_mode)
            chosen_folder, folder_error = photo_destination.poll_browser()
            if chosen_folder:
                dashboard.photo_folder.value = chosen_folder
                dashboard.photo_folder.cursor = len(chosen_folder)
                dashboard.photo_folder.anchor = None
                dashboard.notice = ""
            elif folder_error:
                dashboard.notice = folder_error
            if "photo_browse" in ui_actions and not session.raw_mode:
                photo_destination.browse(dashboard.photo_folder.value)
            if "photo_open" in ui_actions and not session.raw_mode:
                try:
                    photo_destination.open_folder(dashboard.photo_folder.value)
                except (OSError, ValueError, AttributeError) as error:
                    dashboard.notice = f"Could not open photo folder: {error}"
            if dashboard.show_photo or dashboard.photo_folder.value != photo_destination.initial:
                photo_destination.update(dashboard.photo_folder.value, now,
                                         editing=dashboard.focused_field == "photo_folder")
                dashboard.photo_destination_status = photo_destination.status
                dashboard.photo_destination_free = photo_destination.free
            log.timing("dashboard.handle_events", time.monotonic() - ui_started)
            # Read current axes after receiving status; never replay pre-pause input.
            joystick_started = time.monotonic()
            raw = [joystick.get_axis(i) for i in range(joystick.get_numaxes())]
            log.timing("joystick.poll", time.monotonic() - joystick_started)
            sticks = raw[args.yaw_axis], raw[args.pitch_axis], raw[args.carriage_axis]
            yaw = stick_command(sticks[0], args.yaw_deadband, args.speed_scale, args.invert_yaw)
            pitch = stick_command(sticks[1], args.pitch_deadband, args.speed_scale, not args.no_invert_pitch)
            carriage = stick_command(sticks[2], args.height_deadband, args.speed_scale, True)
            jog_directions = tuple((value > 0) - (value < 0) for value in (yaw, pitch, carriage))
            now = time.monotonic()
            with worker.transaction():
                was_automatic = auto.overridable
                if worker.native_takeover:
                    worker.native_takeover = False
                    takeover = True
                    last_jog = None
                if auto.consume_manual_rearm_required():
                    failure_rearm = "await_move"
                    centered_since = None
                    takeover = False
                    log.event("MANUAL_REARM", auto.manual_rearm_reason + "; waiting for a fresh stick displacement")
                session.auto_mode = auto.busy or encoder_setup.pending or worker.camera_motion_held
                takeover_requested = any(abs(value) > args.deadband for value in sticks)
                centered = not takeover_requested and all(abs(value) <= deadband
                                                          for value, deadband in zip(sticks, manual_deadbands))
                centered_since = (now if centered_since is None else centered_since) if centered else None
                if failure_rearm == "await_move" and not centered:
                    failure_rearm = "await_center"
                    log.event("MANUAL_REARM", "fresh stick displacement observed; waiting for centered dwell")
                elif (failure_rearm == "await_center" and centered_since is not None and
                      now - centered_since >= .5):
                    failure_rearm = None
                    log.event("MANUAL_REARM", "fresh centered dwell complete; manual arming enabled")
                if session.state in ("active", "arming") and last_jog is not None and now - last_jog >= COMMAND_TIMEOUT:
                    session.disarm("Command stream paused; center sticks and rearm.", request_stop=True)
                def selected_button(event, button):
                    return (event.type == pygame.JOYBUTTONDOWN and
                            event.instance_id == joystick.get_instance_id() and event.button == button)
                def pressed(event, key):
                    return (event.type == pygame.KEYDOWN and event.key == key and
                            id(event) not in dashboard.photo_folder_keys)
                # Track physical release even outside AUTO. Holding a control across
                # mode entry/completion cannot turn it into another request.
                fresh_buttons = set()
                hat_actions = {}
                for index, event in enumerate(events):
                    if getattr(event, "instance_id", None) != joystick.get_instance_id():
                        continue
                    if event.type == pygame.JOYBUTTONUP:
                        held_buttons.discard(event.button)
                        if event.button == 1:
                            exit_hold.release()
                            log.event("EXIT_HOLD", "B released; pending application exit canceled")
                    elif event.type == pygame.JOYBUTTONDOWN:
                        if event.button not in held_buttons:
                            fresh_buttons.add(index)
                        held_buttons.add(event.button)
                        if event.button == 1:
                            exit_hold.press(now)
                        input_notice = f"Controller button {event.button} down"
                        log.event("CONTROLLER_INPUT", input_notice)
                    elif event.type == pygame.JOYHATMOTION and event.hat == args.move_hat:
                        input_notice = f"Controller hat {event.hat}: {event.value}"
                        log.event("CONTROLLER_INPUT", input_notice)
                        if event.value == (0, 0):
                            hat_neutral = True
                        else:
                            if hat_neutral:
                                hat_actions[index] = {(0, 1): "pitch_up", (0, -1): "pitch_down",
                                                      (1, 0): "yaw_right", (-1, 0): "yaw_left"}.get(event.value)
                            hat_neutral = False
                # Safety actions win over Enter even when queued later in the same
                # pygame batch. No raw move should precede an already-pending stop.
                if "abort" in ui_actions or any(pressed(event, pygame.K_x) for event in events):
                    explicit_abort = True
                    auto.cancel(now, "Operator latched abort")
                    worker.abort = True
                    worker.commands.clear()
                    raise RuntimeError("Operator latched abort")
                b_abort = any(selected_button(event, 1) for event in events)
                if b_abort:
                    explicit_abort = True
                    if not args.dry_run:
                        send(b"X\n")
                    auto.receive("M09 ABORTED", now)
                    session.receive("M09 ABORTED", now)
                    encoder_setup.receive("M09 ABORTED")
                    takeover = False
                    centered_since = last_jog = None
                    log.event("EXIT_HOLD", "B: immediate latched abort; hold continuously for 2 seconds to exit")
                if exit_hold.ready(now):
                    log.event("EXIT_HOLD", "B held for 2 seconds; exiting application")
                    break
                if any(event.type == pygame.QUIT or pressed(event, pygame.K_ESCAPE) for event in events):
                    break
                toggling_raw = any(pressed(event, pygame.K_F2) for event in events)
                safety_stop = ("stop" in ui_actions or
                               any(pressed(event, pygame.K_F12) or pressed(event, pygame.K_SPACE) for event in events))
                photo_mode_changed = ("photo_dry_run" in ui_actions and not session.raw_mode and
                                      not toggling_raw and not b_abort)
                cancel_photo = photo_mode_changed and auto.stepped is not None
                if photo_mode_changed:
                    dashboard.photo_dry_run = not dashboard.photo_dry_run
                    dashboard.notice = ""
                    log.event("PHOTO_MODE", "Dry Run selected" if dashboard.photo_dry_run else "Camera mode selected")
                suppress_submit = (safety_stop or photo_mode_changed or toggling_raw or b_abort or
                                   encoder_setup.pending or worker.camera_motion_held)
                if safety_stop or cancel_photo:
                    takeover = False
                    centered_since = last_jog = None
                    stop = session.stop_raw(now)
                    if safety_stop:
                        auto.cancel(now)
                        log.event("INPUT", "operator STOP; raw command submission suppressed for this input batch")
                    else:
                        auto.cancel(now, "Photo mode changed. Playback canceled. Press START STEPPED to start a new run.")
                    if not args.dry_run:
                        send(stop)
                    else:
                        session.raw_waiting = False
                for index, event in enumerate(events):
                    if id(event) in dashboard.photo_folder_keys:
                        continue
                    key = event.key if event.type == pygame.KEYDOWN else None
                    if key == pygame.K_F3 and not getattr(event, "repeat", False):
                        display_frozen = not display_frozen
                        dashboard.toggle_diagnostics(True)
                        log.event("DISPLAY", "frozen; controls and telemetry remain live" if display_frozen else "live; showing latest state")
                        continue
                    if key == pygame.K_F2 and not getattr(event, "repeat", False):
                        if encoder_setup.pending:
                            continue
                        dashboard.blur_editor()
                        takeover = False
                        auto.leave(now)
                        session.auto_mode = True
                        stop = session.leave_raw(now) if session.raw_mode else session.enter_raw(now)
                        centered_since = None
                        last_jog = None
                        if session.raw_mode:
                            text_input = True
                        else:
                            text_input = False
                        log.event("RAW_MODE", "entered; STOP and disarm" if session.raw_mode else "left; STOP and deliberate rearm required")
                        if not args.dry_run:
                            send(stop)
                        else:
                            session.raw_waiting = False
                        continue
                    if session.raw_mode:
                        if key == pygame.K_TAB:
                            session.raw_text += " "  # Keep Space reserved for STOP in every mode.
                        elif key == pygame.K_BACKSPACE:
                            session.raw_text = session.raw_text[:-1]
                        elif key in (pygame.K_RETURN, pygame.K_KP_ENTER) and not suppress_submit:
                            try:
                                command = session.raw_text
                                words = command.split()
                                verb = words[0].upper() if words else ""
                                celestial_request = verb == "TRACK_RADEC"
                                if celestial_request:
                                    if session.raw_waiting or session.pending_stop:
                                        raise ValueError("Waiting for READY after STOP; press Enter again when ready. Nothing queued.")
                                    data = auto.request_celestial(command, now,
                                        centered_since is not None and now - centered_since >= .5,
                                        dry_run=args.dry_run)
                                    session.last_raw_command = command
                                    session.raw_text = ""
                                    if not args.dry_run:
                                        # F2 is only the entry surface for this
                                        # host-managed workflow. Once accepted
                                        # locally, leave raw mode so every terminal
                                        # celestial path returns to ordinary manual
                                        # readiness. The returned STOP below is the
                                        # one already prepared by AutoSession.
                                        session.leave_raw(now)
                                        text_input = False
                                        session.auto_mode = True
                                        last_jog = centered_since = None
                                        takeover = False
                                elif verb.startswith("CELESTIAL") or verb in ("TRACK_BEGIN", "TRACK_SET"):
                                    raise ValueError("Use TRACK_RADEC <RA hours> <Dec degrees>; celestial motion protocol is host-managed.")
                                else:
                                    if auto.action == "celestial" and verb not in ("STOP", "STATUS", "X"):
                                        raise ValueError("Celestial motion active; STOP before sending another raw command.")
                                    if auto.action == "celestial" and verb in ("STOP", "STATUS") and words[0] != verb:
                                        raise ValueError(f"Firmware commands are case-sensitive; use uppercase {verb}.")
                                    if auto.action == "celestial" and verb in ("STOP", "STATUS") and len(words) != 1:
                                        raise ValueError(f"Use {verb} without arguments.")
                                    data = session.submit_raw()
                            except ValueError as error:
                                notice = str(error)
                                log.event("RAW_NOT_SENT", notice)
                                lines[:] = (lines + [notice])[-8:]
                            else:
                                if args.dry_run:
                                    log.event("RAW_DRY_RUN", repr(data))
                                elif celestial_request:
                                    log.event("CELESTIAL_REQUEST", session.last_raw_command)
                                    if data is not None:
                                        send(data)
                                else:
                                    send(data, raw_command=True)
                                    auto.raw_sent(session.last_raw_command, now)
                                label = "CELESTIAL REQUEST" if celestial_request else "RAW TX"
                                echo = f"{'RAW DRY RUN' if args.dry_run else label}: {session.last_raw_command!r}"
                                print(echo)
                                lines[:] = (lines + [echo])[-8:]
                        elif event.type == pygame.TEXTINPUT and event.text != " ":
                            # Only explicit editor text is accepted, never KEYDOWN
                            # unicode or joystick buttons. Keep input a single line.
                            session.raw_text += "".join(character for character in event.text if character.isprintable())
                        continue
                    if auto.enabled:
                        if suppress_submit:
                            continue
                        action = hat_actions.get(index)
                        if index in fresh_buttons:
                            if event.button == args.increment_button:
                                auto.increment = 2 if auto.increment == 1 else 1
                            elif event.button == args.duration_button:
                                if auto.phase == "READY":
                                    auto.duration = {5: 10, 10: 20, 20: 5}[auto.duration]
                            else:
                                action = {args.capture_a_button: "capture_a", args.capture_b_button: "capture_b",
                                          args.return_a_button: "return_a", args.play_button: "play",
                                          args.level_button: "level", args.north_button: "north"}.get(event.button)
                        if action:
                            data = auto.request(action, now, centered_since is not None and now - centered_since >= 0.5)
                            if data is not None:
                                session.stop_raw(now)
                                session.auto_mode = True
                                last_jog = None
                                centered_since = None
                                takeover = False
                                log.event("AUTO_TX", repr(data))
                                if args.dry_run:
                                    print(f"AUTO DRY RUN: {data!r}")
                                    auto.cancel(now, "Dry run: no firmware response or movement; captures require firmware.")
                                    auto.receive("M09 READY", now)
                                else:
                                    send(data)
                            else:
                                log.event("AUTO_NOT_SENT", auto.note)
                        continue
                if not session.raw_mode and not suppress_submit:
                    # GUI buttons use the exact same AutoSession request paths as
                    # their existing gamepad equivalents. No motion policy lives
                    # in the dashboard.
                    for action in ui_actions:
                        if action in ("stop", "abort", "diagnostics"):
                            continue
                        if action in ("track", "track_selected"):
                            try:
                                command = (dashboard.selected_target(now) if action == "track_selected" else
                                           dashboard.celestial_command())
                                data = auto.request_celestial(
                                    command, now,
                                    centered_since is not None and now - centered_since >= .5,
                                    dry_run=args.dry_run)
                                session.last_raw_command = command if isinstance(command, str) else command.describe()
                            except ValueError as error:
                                notice = str(error)
                                dashboard.notice = notice
                                log.event("CELESTIAL_NOT_SENT", notice)
                                lines[:] = (lines + [notice])[-8:]
                            else:
                                dashboard.show_targets = False
                                dashboard.notice = "Celestial request accepted by host."
                                log.event("CELESTIAL_REQUEST", session.last_raw_command)
                                if args.dry_run:
                                    print(f"AUTO DRY RUN: {command!r}")
                                elif data is not None:
                                    session.stop_raw(now)
                                    session.auto_mode = True
                                    last_jog = centered_since = None
                                    takeover = False
                                    send(data)
                            continue
                        if action == "track_here":
                            try:
                                data = auto.request_track_here(
                                    now, centered_since is not None and now - centered_since >= .5,
                                    session.sensor_fields, session.sensor_status_at, dry_run=args.dry_run)
                            except ValueError as error:
                                notice = str(error)
                                dashboard.notice = notice
                                log.event("CELESTIAL_NOT_SENT", notice)
                                lines[:] = (lines + [notice])[-8:]
                            else:
                                dashboard.notice = "Current pointing captured for celestial tracking."
                                log.event("CELESTIAL_REQUEST", auto.celestial_status)
                                if args.dry_run:
                                    print("AUTO DRY RUN: TRACK HERE")
                                elif data is not None:
                                    session.stop_raw(now)
                                    session.auto_mode = True
                                    last_jog = centered_since = None
                                    takeover = False
                                    send(data)
                            continue
                        if action in ("set_north", "set_level", "level", "north", "capture_a", "capture_b", "return_a", "play", "play_stepped"):
                            if action == "play_stepped":
                                try:
                                    auto.photo_settings = dashboard.photo_settings()
                                except ValueError as error:
                                    dashboard.notice = str(error)
                                    continue
                            data = auto.request(action, now, centered_since is not None and now - centered_since >= .5)
                            if data is not None:
                                if action != "play_stepped":
                                    dashboard.show_photo = False
                                else:
                                    dashboard.notice = ""
                                session.stop_raw(now)
                                session.auto_mode = True
                                last_jog = centered_since = None
                                takeover = False
                                log.event("AUTO_TX", repr(data))
                                if args.dry_run:
                                    print(f"AUTO DRY RUN: {data!r}")
                                    auto.cancel(now, "Dry run: no firmware response or movement; captures require firmware.")
                                    auto.receive("M09 READY", now)
                                else:
                                    send(data)
                            else:
                                log.event("AUTO_NOT_SENT", auto.note)
                # A deliberate stick displacement cancels the entire sequence before
                # any prepared follow-up can be sent. Wait for STOP/READY and the zero
                # JOG acknowledgment, then use only the current live stick value.
                if (not suppress_submit and takeover_requested and
                        (auto.overridable or (was_automatic and auto.phase == "READY"))):
                    if session.raw_mode:
                        # Explicit manual intervention leaves an executing raw motion,
                        # using the same STOP/READY/zero-JOG handoff as button actions.
                        session.raw_mode = session.raw_waiting = False
                        text_input = False
                    stop = session.stop_raw(now)
                    if not args.dry_run:
                        send(stop)
                    auto.cancel(now, "Joystick takeover: braking, then manual JOG.")
                    takeover = True
                    last_jog = None
                session.auto_mode = auto.busy or encoder_setup.pending or worker.camera_motion_held
                if worker.camera_motion_held:
                    session.readiness_note = "Motion paused while the issued shutter request finishes."
                if encoder_setup.pending:
                    centered_since = last_jog = None
                    session.readiness_note = "Applying encoder ratios; waiting for stopped READY and confirmation."
                if not session.raw_mode and not auto.busy and not suppress_submit and now >= next_send:
                    centered_ready = centered_since is not None and now - centered_since >= .5
                    if (failure_rearm is None or takeover) and session.arm(now, takeover or centered_ready):
                        last_jog = None
                        failure_rearm = None
                        takeover = False
                if session.pending_stop:
                    takeover = False
                # Starts, releases and reversals use the current sample immediately.
                direction_changed = session.state == "active" and jog_directions != last_jog_directions
                if now >= next_send or direction_changed:
                    if not args.dry_run:
                        frame = session.frame(now, yaw, pitch, carriage)
                        if frame:
                            if frame == b"STOP\n" and auto.enabled:
                                auto.cancel(now)
                            send(frame)
                            if frame.startswith(b"JOG "):
                                last_jog = now
                                last_jog_directions = jog_directions if session.state == "active" else (0, 0, 0)
                    next_send = now + SEND_INTERVAL  # No catch-up bursts of old input.
                if auto.action == "celestial":
                    log.sampled("celestial", "CELESTIAL", " | ".join(auto.celestial_display_lines()),
                                now, 1.0, auto.phase)
                elif auto.celestial_status and celestial_last_status != (auto.phase, auto.note):
                    log.event("CELESTIAL", f"{auto.phase}: {auto.note}")
                celestial_last_status = (auto.phase, auto.note)
                log.state(session)
                if args.dry_run:
                    log.sampled("dry_input", "INPUT_ONLY", f"yaw={yaw} pitch={pitch} carriage={carriage} raw={raw}", now, 0.5)
                # Cache only presentation text. Protocol state, RX/logging, joystick
                # processing and the raw-command editor above always remain live.
                if not display_frozen or diagnostic_snapshot is None:
                    diagnostic_snapshot = session.diagnostic_lines(now) + [""] if not args.dry_run else []
                    response_snapshot = list(lines)
                display_session, display_auto, auto_lines = worker.snapshots()
            worker.synchronize()
            if text_input is True:
                pygame.key.start_text_input()
            elif text_input is False:
                pygame.key.stop_text_input()
            draw_started = time.monotonic()
            try:
                dashboard.draw(
                    screen, now=now, session=display_session, auto=display_auto,
                    joystick_name=joystick.get_name(),
                    serial_label="DRY RUN - CLOSED" if args.dry_run else f"{args.port} | {display_session.state.upper()}",
                    yaw=yaw, pitch=pitch, carriage=carriage, centered=centered,
                    raw_axes=raw, input_notice=(f"B abort sent. Exit in {max(0, 2 - (now - exit_hold.started)):.1f}s; release to keep dashboard open."
                                               if exit_hold.started is not None else dashboard.notice or input_notice),
                    log_label=(log.path.name if log.path else "UNAVAILABLE"),
                    display_frozen=display_frozen,
                    diagnostic_lines=(diagnostic_snapshot + auto_lines),
                    response_lines=response_snapshot)
            finally:
                log.timing("dashboard.draw", time.monotonic() - draw_started)
            sleep_started = time.monotonic()
            time.sleep(0.005)
            log.timing("time.sleep", time.monotonic() - sleep_started)
            log.timing("host.main_loop", time.monotonic() - loop_started)
    except KeyboardInterrupt:
        failed = True
        log.exception("Operator Ctrl+C stop")
        print("Operator Ctrl+C stop")
    except Exception as error:
        failed = True
        log.exception("Python controller stopped")
        print(f"Stopped: {error}")
    finally:
        if worker is not None:
            try:
                worker.close(explicit_abort)
            except Exception:
                failed = True
                log.exception("Communications cleanup failed")
        elif port is not None:
            port.close()  # Worker creation failed before any motion was submitted.
        auto.close()  # Invalidates optional astronomy work without waiting for its thread.
        if pygame is not None:
            try:
                pygame.quit()
            except Exception:
                log.exception("pygame cleanup failed")
        log.state(session)
        log.close(1 if failed else 0)
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
