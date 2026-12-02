"""Xbox AUTO integration using dummy SDL and a single simulated serial port."""
import contextlib
import io
import os
from pathlib import Path
import sys
import tempfile
import unittest
from types import SimpleNamespace
from host_test_support import assert_stream_equivalent
from unittest import mock

os.environ["SDL_VIDEODRIVER"] = "dummy"
os.environ["SDL_AUDIODRIVER"] = "dummy"
os.environ["PYGAME_HIDE_SUPPORT_PROMPT"] = "1"
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import pygame
import serial
import xbox_control
from nikon_camera import CaptureResult


def button(value, up=False):
    return pygame.event.Event(pygame.JOYBUTTONUP if up else pygame.JOYBUTTONDOWN, instance_id=42, button=value)


def tap(value):
    return [button(value), button(value, True)]


def key(value):
    return pygame.event.Event(pygame.KEYDOWN, key=value)


def hat(value):
    return pygame.event.Event(pygame.JOYHATMOTION, instance_id=42, hat=0, value=value)


class AutoUiTests(unittest.TestCase):
    def test_encoder_display_failures_leave_manual_and_keyframe_serial_stream_unchanged(self):
        actions = [(.7, lambda port: port.axes.__setitem__(1, -.8)),
                   (.8, lambda port: port.axes.__setitem__(1, 0)),
                   (.9, tap(4)), (1.2, tap(5)), (1.8, tap(10))]
        baseline = self.run_ui(actions, until=3.5)
        def telemetry(port):
            port.rx += (b"ORIENTATION_STATE protocol=2 feedback=AS5600 level_set=YES north_set=YES available=YES has_sample=YES fresh=YES age_ms=10 "
                        b"heading=123 physical_pitch=12 pitch_axis=PITCH roll=UNAVAILABLE\n")
        def failed(port):
            port.rx += (b"ORIENTATION_STATE protocol=2 feedback=AS5600 level_set=YES north_set=YES available=NO has_sample=NO fresh=NO age_ms=4294967295 "
                        b"heading=nan physical_pitch=inf roll=UNAVAILABLE\n")
        def stale(port):
            port.rx += (b"ORIENTATION_STATE protocol=2 feedback=AS5600 level_set=YES north_set=YES available=YES has_sample=YES fresh=NO age_ms=4000 "
                        b"heading=123 physical_pitch=12 pitch_axis=PITCH roll=UNAVAILABLE\n")
        result, writes, _, auto, frames, _ = self.run_ui(
            actions + [(.65, telemetry), (.75, failed), (1.0, stale), (1.9, failed), (2.4, telemetry)],
            until=3.5)
        self.assertEqual(result, 0)
        assert_stream_equivalent(self, writes, baseline[1])
        self.assertEqual(auto.frames, baseline[3].frames)
        self.assertTrue(any(data == b"JOG 0 665 0\n" for _, data in writes))
        self.assertTrue(any(data.startswith(b"KEYMOVE ") for _, data in writes))
        rows = [row for _, frame in frames for row in frame]
        self.assertIn("UNAVAILABLE", rows)
        self.assertIn("STALE", rows)
        self.assertIn("12.000°", rows)

    def run_ui(self, actions=(), *, until=2.5, dry_run=False, snapshots=True, camera=None):
        class Clock:
            now = 0.0
            def monotonic(self):
                return self.now
            def sleep(self, amount):
                self.now += amount

        clock = Clock()
        session = xbox_control.ManualSession()
        auto = xbox_control.AutoSession()
        writes, frames, rendered = [], [], []

        class FakeCamera:
            """Deterministic completion mailbox; no camera software/USB in UI tests."""
            result = None
            def submit(self, request, *, preparation=False, session=None):
                self.result = (CaptureResult(request, session=SimpleNamespace(folder="fixture")) if preparation
                               else CaptureResult(request, images=("fixture.nef",)))
                return True
            def poll_progress(self):
                return ()
            def watch_destination(self, session):
                pass
            def destination_error(self):
                return ""
            def poll(self):
                result, self.result = self.result, None
                return result
            def cancel(self, request):
                self.result = None
            def close(self):
                self.result = None

        class Port:
            rx = b""
            mode = "READY"
            positions = (100, -200, 300)
            axes = [0.0] * 6
            completion = None
            outcome = "PASS"
            reject_keymove = False
            motion_duration = .2
            closed = False
            @property
            def in_waiting(self):
                return len(self.rx)
            def read(self, size):
                data, self.rx = self.rx[:size], self.rx[size:]
                return data
            def write(self, data):
                writes.append((clock.now, data))
                words = data.decode("ascii").split()
                if words[0] == "STOP":
                    self.completion = None
                    self.mode = "READY"
                    self.rx += b"M09 READY\n"
                elif words[0] == "STATUS":
                    self.rx += f"M09 {self.mode}\n".encode()
                elif words[0] == "X":
                    self.mode, self.completion = "ABORTED", None
                    self.rx += b"M09 ABORTED\n"
                elif words[0] == "SNAP" and snapshots:
                    self.rx += (f"KEYFRAME_SNAPSHOT id={words[1]} epoch=42 yaw_steps={self.positions[0]} "
                                f"pitch_steps={self.positions[1]} carriage_steps={self.positions[2]} "
                                "heading=290 physical_pitch=-40 orientation_valid=YES orientation_age_ms=10 unhomed=YES "
                                "keymove_planner=1 keymove_speed_hz=2000/2400/2000 keymove_accel=2000/2400/2000 "
                                "keymove_min_ms=1000 keymove_max_ms=60000\n").encode()
                elif words[0] in ("KEYMOVE", "KEYRETURN"):
                    if self.reject_keymove and words[0] == "KEYMOVE":
                        self.rx += f"KEYMOVE REJECTED id={words[1]} reason=axis=yaw min_ms=1460 detail=duration too short\nM09 READY\n".encode()
                        return len(data)
                    self.mode = "BUSY"
                    self.rx += f"KEYMOVE ACCEPTED id={words[1]} epoch=42 duration_ms={words[6] if len(words) == 7 else 200}\nM09 BUSY\n".encode()
                    self.completion = (clock.now + .2, words[1], tuple(int(value) for value in words[3:6]))
                elif words[0] in ("LEVEL", "NORTH"):
                    self.mode = "BUSY"
                    self.rx += f"{words[0]} ACCEPTED deadline_ms=90000\nM09 BUSY\n".encode()
                    self.completion = (clock.now + self.motion_duration, words[0], self.positions)
                elif words[0] in ("MOVE", "POSE"):
                    self.mode = "BUSY"
                    self.rx += b"POSE ACCEPTED: fixture\nM09 BUSY\n"
                    self.completion = (clock.now + .2, None, self.positions)
                elif words[0] == "JOG" and self.mode == "READY":
                    self.mode = "MANUAL"
                    self.rx += b"MANUAL READY: fixture\n"
                return len(data)
            def close(self):
                self.closed = True

        port = Port()
        joystick = mock.Mock()
        joystick.get_numaxes.return_value = 6
        joystick.get_instance_id.return_value = 42
        joystick.get_name.return_value = "Simulated Xbox AUTO"
        joystick.get_axis.side_effect = lambda index: port.axes[index]
        schedule = list(actions)
        schedule.sort(key=lambda item: item[0])
        sent = set()

        def events(*, pump=False):
            self.assertFalse(pump)
            if port.completion is not None and clock.now >= port.completion[0]:
                _, ident, port.positions = port.completion
                port.completion = None
                port.mode = "READY"
                if ident in ("LEVEL", "NORTH"):
                    port.rx += f"{ident} RESULT: {port.outcome}\nFINAL RESULT: {port.outcome}\n".encode()
                else:
                    port.rx += (f"KEYMOVE RESULT id={ident} epoch=42 status=PASS yaw_steps={port.positions[0]} "
                                f"pitch_steps={port.positions[1]} carriage_steps={port.positions[2]} elapsed_ms=10000 concurrent_axes=3\n".encode()
                                if ident else b"FINAL RESULT: PASS\n")
                port.rx += b"M09 READY\n"
                if port.outcome != "PASS":
                    port.rx += b"OPERATION FAILED: ENCODER recovery expired\n"
            values = []
            for index, (at, items) in enumerate(schedule):
                if clock.now >= at and index not in sent:
                    sent.add(index)
                    if callable(items):
                        values.extend(items(port) or [])
                    else:
                        values.extend(items)
            if clock.now >= until:
                values.append(pygame.event.Event(pygame.QUIT))
            return values

        original_font = pygame.font.SysFont
        def make_font(*args):
            font = original_font(*args)
            wrapper = mock.Mock(wraps=font)
            def render(value, *args):
                rendered.append(value)
                return font.render(value, *args)
            wrapper.render.side_effect = render
            return wrapper
        def flip():
            frames.append((clock.now, list(rendered)))
            rendered.clear()

        with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()), \
             mock.patch.object(xbox_control, "safety_reader", return_value=None), \
             mock.patch.object(pygame.joystick, "get_count", return_value=1), \
             mock.patch.object(pygame.joystick, "Joystick", return_value=joystick), \
             mock.patch.object(pygame.event, "get", side_effect=events), \
             mock.patch.object(pygame.font, "SysFont", side_effect=make_font), \
             mock.patch.object(pygame.display, "flip", side_effect=flip), \
             mock.patch.object(serial, "Serial", return_value=port) as opener, \
             mock.patch.object(xbox_control, "ManualSession", return_value=session), \
             mock.patch.object(xbox_control, "AutoSession", return_value=auto), \
             mock.patch.object(xbox_control, "CameraWorker", return_value=camera or FakeCamera()) as camera_factory, \
             mock.patch.object(xbox_control, "time", clock):
            result = xbox_control.main((["--dry-run"] if dry_run else []) + ["--log-dir", folder])
            log = next(Path(folder).glob("*.log")).read_text(encoding="utf-8")
        if dry_run:
            camera_factory.assert_not_called()
            opener.assert_not_called()
            self.assertEqual(writes, [])
        else:
            opener.assert_called_once()
            self.assertTrue(port.closed)
        return result, writes, session, auto, frames, log

    def test_capture_manual_reposition_and_play_from_arbitrary_position(self):
        result, writes, session, auto, _, log = self.run_ui([
            (.8, tap(4)), (1.0, lambda port: setattr(port, "positions", (112, -191, 318))),
            (1.1, tap(5)), (1.8, tap(10))], until=3.5)
        self.assertEqual(result, 0)
        commands = [data for _, data in writes if data.startswith((b"KEYMOVE", b"KEYRETURN"))]
        self.assertEqual(commands, [b"KEYRETURN 4 42 100 -200 300\n", b"KEYMOVE 6 42 112 -191 318 10000\n"])
        self.assertEqual(auto.frames["A"].steps, (100, -200, 300))
        self.assertEqual(auto.frames["B"].steps, (112, -191, 318))
        self.assertTrue(any(data.startswith(b"JOG") for _, data in writes))
        self.assertFalse(any(1.8 <= at <= 2.4 and data.startswith(b"JOG") for at, data in writes))
        self.assertIn("KEYMOVE RESULT", log)

    def test_manual_movement_between_captures_preserves_a_and_b(self):
        def move(port):
            port.axes[1] = -.8
            port.positions = (100, -230, 300)  # Generated-position fixture response.
        def center(port):
            port.axes[1] = 0
        result, writes, _, auto, _, _ = self.run_ui([
            (.8, tap(4)), (1.4, move), (1.6, center), (1.7, tap(5))])
        self.assertEqual(result, 0)
        self.assertTrue(any(1.4 < at < 1.6 and data == b"JOG 0 665 0\n" for at, data in writes))
        self.assertEqual(auto.frames["A"].steps, (100, -200, 300))
        self.assertEqual(auto.frames["B"].steps, (100, -230, 300))

    def test_stick_override_return_and_play_resumes_manual_without_centering(self):
        for offset in (True, False):
            with self.subTest(returning=offset):
                actions = [(.8, tap(4))]
                if offset:
                    actions.append((1.0, lambda port: setattr(port, "positions", (112, -191, 318))))
                actions += [(1.1, tap(5)), (1.8, tap(10)),
                            (1.9, lambda port: port.axes.__setitem__(1, -.8))]
                result, writes, session, auto, _, _ = self.run_ui(actions, until=2.4)
                self.assertEqual(result, 0)
                self.assertTrue(any(at >= 1.9 and data == b"STOP\n" for at, data in writes))
                self.assertTrue(any(1.9 < at < 2.1 and data == b"JOG 0 665 0\n" for at, data in writes))
                self.assertEqual(len(auto.frames), 2)
                self.assertEqual(len([data for _, data in writes if data.startswith((b"KEYMOVE", b"KEYRETURN"))]), 1)

    def test_capture_while_stick_deflected_stops_before_snapshot(self):
        result, writes, _, auto, _, _ = self.run_ui([
            (.7, lambda port: port.axes.__setitem__(1, -.8)), (.8, tap(4))])
        self.assertEqual(result, 0)
        self.assertIn("A", auto.frames)
        before = [data for at, data in writes if .8 <= at < 1]
        self.assertEqual(before[:2], [b"STOP\n", b"SNAP 1\n"])
        self.assertFalse(any(data.startswith(b"JOG") for at, data in writes if at >= .8))

    def test_deadband_noise_does_not_override_play(self):
        result, writes, _, auto, _, _ = self.run_ui([
            (.8, tap(4)), (1.1, tap(5)), (1.8, tap(10)),
            (1.9, lambda port: port.axes.__setitem__(1, .14))])
        self.assertEqual(result, 0)
        self.assertFalse(any(1.9 <= at < 2.2 and data == b"STOP\n" for at, data in writes))
        self.assertIn("A", auto.frames)

    def test_stop_and_abort_win_over_play_in_same_batch(self):
        for safety in (key(pygame.K_SPACE), key(pygame.K_F12), key(pygame.K_F2),
                       button(1), key(pygame.K_x)):
            with self.subTest(safety=safety):
                _, writes, _, _, _, _ = self.run_ui([
                    (.8, tap(4)), (1.1, tap(5)), (1.8, tap(10) + [safety])])
                self.assertFalse(any(data.startswith((b"KEYMOVE", b"KEYRETURN")) for _, data in writes))
                self.assertEqual(len([data for _, data in writes if data.startswith(b"SNAP")]), 2)
                self.assertTrue(any(at >= 1.8 and data.strip() in (b"STOP", b"X") for at, data in writes))

    def test_b_tap_and_release_cancel_exit_but_preserve_immediate_abort(self):
        for release_at in (.82, 2.6):
            result, writes, _, _, frames, log = self.run_ui(
                [(.8, [button(1)]), (release_at, [button(1, True)])], until=3.2)
            self.assertEqual(result, 0)
            self.assertGreater(frames[-1][0], 3)
            self.assertTrue(any(.8 <= at < .85 and data == b"X\n" for at, data in writes))
            self.assertFalse(any(at >= .8 and data.startswith(b"JOG ") for at, data in writes))
            self.assertIn("pending application exit canceled", log)
            self.assertNotIn("B held for 2 seconds; exiting", log)

    def test_b_continuous_hold_exits_at_two_seconds(self):
        result, writes, _, _, frames, log = self.run_ui([(.8, [button(1)])], until=4)
        self.assertEqual(result, 0)
        self.assertGreaterEqual(writes[-1][0], 2.8)
        self.assertLess(writes[-1][0], 2.85)
        self.assertLess(frames[-1][0], 2.85)
        self.assertIn("B held for 2 seconds; exiting application", log)

    def test_photo_editor_runs_waypoints_and_logs_camera_events(self):
        dashboard_type = xbox_control.OperatorDashboard
        def create_dashboard(*args, **kwargs):
            dashboard = dashboard_type(*args, **kwargs)
            dashboard.show_photo = True
            dashboard.focused_field = "photo_segments"
            dashboard.photo_segments.value = "3"
            dashboard.photo_settle.value = "0.15"
            dashboard.photo_post.value = "0.1"
            return dashboard
        with mock.patch.object(xbox_control, "OperatorDashboard", side_effect=create_dashboard):
            result, writes, _, auto, _, log = self.run_ui([
                (.8, tap(4)), (1.0, lambda port: setattr(port, "positions", (181, -283, 341))),
                (1.1, tap(5)), (1.8, [key(pygame.K_RETURN)])], until=5)
        self.assertEqual(result, 0)
        waypoints = [tuple(map(int, data.split()[3:6])) for _, data in writes if data.startswith(b"KEYMOVE ")]
        self.assertEqual(waypoints, [(127, -228, 314), (154, -255, 327), (181, -283, 341)])
        self.assertEqual(log.count("CAMERA_TRIGGER segment="), 3)
        self.assertIn("CAMERA_PREFLIGHT_RESULT accepted=True", log)
        self.assertEqual(log.count("CAMERA_RESULT accepted=True"), 3)
        self.assertIsNone(auto.stepped)

    def run_photo_ui(self, schedule, *, until, camera=None):
        dashboard_type = xbox_control.OperatorDashboard
        dashboard = None
        def create_dashboard(*args, **kwargs):
            nonlocal dashboard
            dashboard = dashboard_type(*args, **kwargs)
            dashboard.show_photo = True
            dashboard.photo_segments.value = "3"
            dashboard.photo_settle.value = "0.05"
            dashboard.photo_post.value = "0.05"
            dashboard.photo_exposure.value = "0.5"
            return dashboard
        def click(*names):
            return lambda _: [pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=dashboard.buttons[name].center)
                              for name in names]
        with mock.patch.object(xbox_control, "OperatorDashboard", side_effect=create_dashboard):
            return self.run_ui([(.8, tap(4)), (1.0, lambda port: setattr(port, "positions", (181, -283, 341))),
                                (1.1, tap(5))] + schedule(click), until=until, camera=camera)

    def test_dry_run_uses_serial_returns_to_a_and_completes_at_b_without_nikon(self):
        with mock.patch.object(xbox_control, "NikonCamera") as nikon:
            result, writes, session, auto, frames, log = self.run_photo_ui(
                lambda click: [(1.5, click("photo_dry_run")), (1.8, click("play_stepped"))], until=5.3)
        nikon.assert_not_called()
        self.assertEqual(result, 0)
        commands = [data.split() for _, data in writes if data.startswith((b"KEYRETURN ", b"KEYMOVE "))]
        self.assertEqual([cmd[0] for cmd in commands], [b"KEYRETURN"] + [b"KEYMOVE"] * 3)
        self.assertEqual([tuple(map(int, cmd[3:6])) for cmd in commands],
                         [(100, -200, 300), (127, -228, 314), (154, -255, 327), (181, -283, 341)])
        self.assertIn("Dry Run: Simulated photo 3 of 3", [row for _, frame in frames for row in frame])
        self.assertIn("Dry Run complete at B", auto.note)
        self.assertEqual(log.count("PHOTO_PROGRESS Dry Run: Simulated photo"), 4)
        self.assertNotIn("CAMERA_TRIGGER", log)
        self.assertEqual(session.state, "active")

    def test_abort_during_dry_run_motion_or_exposure_stops_the_sequence(self):
        for at, during_exposure in ((2.35, False), (2.65, True)):
            with self.subTest(during_exposure=during_exposure), mock.patch.object(xbox_control, "NikonCamera") as nikon:
                result, writes, session, auto, frames, log = self.run_photo_ui(
                    lambda click: [(1.5, click("photo_dry_run")), (1.8, click("play_stepped")), (at, tap(1))],
                    until=3.5)
                nikon.assert_not_called()
                self.assertEqual(result, 0)
                self.assertTrue(any(data == b"X\n" for _, data in writes))
                self.assertEqual(sum(data.startswith(b"KEYMOVE ") for _, data in writes), 1)
                self.assertFalse(any(data.startswith(b"JOG ") for stamp, data in writes if stamp >= at))
                self.assertEqual((auto.phase, session.state), ("FAULT", "fault"))
                self.assertIn("Simulated photo 0 of 3", auto.photo_progress)
                self.assertEqual(any("PHOTO_CAPTURE" in rows for stamp, rows in frames if stamp < at), during_exposure)
                self.assertNotIn("CAMERA_TRIGGER", log)

    def test_switching_out_of_dry_run_stops_and_does_not_start_camera(self):
        with mock.patch.object(xbox_control, "NikonCamera") as nikon:
            _, writes, session, auto, _, log = self.run_photo_ui(
                lambda click: [(1.5, click("photo_dry_run")), (1.8, click("play_stepped")),
                               (2.65, click("photo_dry_run", "play_stepped"))], until=3.6)
        nikon.assert_not_called()
        self.assertEqual([data for at, data in writes if 2.65 <= at < 2.8 and data != b"STATUS\n"], [b"STOP\n"])
        self.assertEqual(sum(data.startswith(b"KEYMOVE ") for _, data in writes), 1)
        self.assertIn("PHOTO_MODE Camera mode selected", log)
        self.assertIn("Press START STEPPED", auto.note)
        self.assertIsNone(auto.stepped)
        self.assertEqual(session.state, "active")

    def test_switching_camera_to_dry_run_cancels_in_flight_capture_and_ignores_result(self):
        camera = mock.Mock()
        late_reports = []
        def submit(request, *, preparation=False, session=None):
            if preparation:
                late_reports.append(CaptureResult(request, session=SimpleNamespace(folder="fixture")))
            return True
        camera.submit.side_effect = submit
        camera.poll_progress.return_value = ()
        camera.destination_error.return_value = ""
        camera.poll.side_effect = lambda: late_reports.pop() if late_reports else None
        def late_result(_):
            capture = camera.submit.call_args.args[0]
            late_reports.append(CaptureResult(capture, images=("late.nef",)))
        _, writes, session, auto, _, log = self.run_photo_ui(
            lambda click: [(1.8, click("play_stepped")), (2.65, click("photo_dry_run")), (2.8, late_result)],
            until=3.6, camera=camera)
        self.assertEqual(camera.submit.call_count, 2)
        camera.cancel.assert_called_with(camera.submit.call_args.args[0])
        self.assertEqual(sum(data.startswith(b"KEYMOVE ") for _, data in writes), 1)
        self.assertIn("CAMERA_RESULT accepted=False", log)
        self.assertIsNone(auto.stepped)
        self.assertEqual(session.state, "active")

    def test_delayed_preflight_failure_leaves_ui_live_and_rearms_with_original_error(self):
        camera = mock.Mock()
        reports = []
        camera.submit.return_value = True
        camera.poll_progress.return_value = ()
        camera.poll.side_effect = lambda: reports.pop() if reports else None

        def fail(_):
            request = camera.submit.call_args.args[0]
            reports.append(CaptureResult(request, error="Nikon USB connection lost"))

        _, writes, session, auto, frames, log = self.run_photo_ui(
            lambda click: [(1.8, click("play_stepped")), (3.0, fail),
                           (3.4, lambda port: port.axes.__setitem__(0, .8)),
                           (3.55, lambda port: port.axes.__setitem__(0, 0))], until=4.4, camera=camera)
        self.assertFalse(any(data.startswith((b"KEYMOVE ", b"KEYRETURN ")) for _, data in writes))
        self.assertIn("CAMERA_PREFLIGHT_RESULT accepted=True outcome=failed", log)
        self.assertIn("Nikon USB connection lost", auto.photo_error)
        self.assertEqual(auto.phase, "READY")
        self.assertEqual(session.state, "active")
        self.assertGreater(sum(2.0 < at < 3.0 for at, _ in frames), 10)
        self.assertTrue(any(2.0 < at < 3.0 and data == b"STATUS\n" for at, data in writes))

    def test_photo_rejection_requires_displacement_then_center_before_manual_rearm(self):
        dashboard_type = xbox_control.OperatorDashboard
        def create_dashboard(*args, **kwargs):
            dashboard = dashboard_type(*args, **kwargs)
            dashboard.show_photo = True
            dashboard.focused_field = "photo_segments"
            return dashboard
        with mock.patch.object(xbox_control, "OperatorDashboard", side_effect=create_dashboard):
            _, writes, _, auto, _, log = self.run_ui([
                (.8, tap(4)), (1.1, tap(5)),
                (1.7, lambda port: setattr(port, "reject_keymove", True)),
                (1.8, [key(pygame.K_RETURN)]),
                (3.0, lambda port: port.axes.__setitem__(0, .8)),
                (3.2, lambda port: port.axes.__setitem__(0, 0))], until=4.2)
        self.assertEqual(sum(data.startswith(b"KEYMOVE ") for _, data in writes), 1)
        self.assertFalse(any(2.0 <= at < 3.69 and data.startswith(b"JOG ") for at, data in writes))
        self.assertTrue(any(at >= 3.69 and data == b"JOG 0 0 0\n" for at, data in writes))
        self.assertIn("waiting for a fresh stick displacement", log)
        self.assertNotIn("CAMERA_TRIGGER", log)
        self.assertIsNone(auto.stepped)

    def test_joystick_takeover_cancels_photo_settle_before_exposure(self):
        dashboard_type = xbox_control.OperatorDashboard
        def create_dashboard(*args, **kwargs):
            dashboard = dashboard_type(*args, **kwargs)
            dashboard.show_photo = True
            dashboard.focused_field = "photo_segments"
            dashboard.photo_settle.value = "10"
            return dashboard
        with mock.patch.object(xbox_control, "OperatorDashboard", side_effect=create_dashboard):
            _, writes, _, auto, _, log = self.run_ui([
                (.8, tap(4)), (1.1, tap(5)), (1.8, [key(pygame.K_RETURN)]),
                (2.5, lambda port: port.axes.__setitem__(0, .8))], until=3.4)
        self.assertNotIn("CAMERA_TRIGGER", log)
        self.assertEqual(sum(data.startswith(b"KEYMOVE ") for _, data in writes), 1)
        self.assertTrue(any(at >= 2.5 and data.startswith(b"JOG ") for at, data in writes))
        self.assertIsNone(auto.stepped)

    def test_focus_changes_do_not_interrupt_keyframe_playback(self):
        actions = [(.8, tap(4)), (1.1, tap(5)), (1.8, tap(10))]
        baseline = self.run_ui(actions, until=2.5)
        result, writes, _, auto, _, _ = self.run_ui(
            actions + [(1.9, [pygame.event.Event(pygame.WINDOWFOCUSLOST)]),
                       (2.2, [pygame.event.Event(pygame.WINDOWFOCUSGAINED)])], until=2.5)
        self.assertEqual(result, 0)
        assert_stream_equivalent(self, writes, baseline[1])
        self.assertEqual(auto.phase, baseline[3].phase)

    def test_raw_mode_disables_keyframe_buttons(self):
        _, writes, session, auto, _, _ = self.run_ui([
            (.8, tap(4)), (1.0, [key(pygame.K_F2)]),
            (1.1, tap(3) + tap(5) + tap(2) + tap(10) + [hat((0, 1))])])
        self.assertTrue(session.raw_mode)
        self.assertEqual(auto.duration, 10)
        self.assertEqual(len([data for _, data in writes if data.startswith(b"SNAP")]), 1)
        self.assertFalse(any(at >= 1 and data.startswith((b"JOG", b"MOVE", b"KEYMOVE")) for at, data in writes))

    def test_f3_keeps_action_status_and_capture_live(self):
        _, _, _, auto, frames, log = self.run_ui([
            (.7, [key(pygame.K_F3)]), (.8, tap(4)), (1.1, tap(5)), (1.8, tap(10))])
        frozen = ["\n".join(rows) for stamp, rows in frames if stamp > 1.85]
        self.assertTrue(any("DISPLAY FROZEN" in rows and "KEYMOVE_ACTIVE" in rows for rows in frozen))
        self.assertTrue(any("A=(100, -200, 300)" in rows for rows in frozen))
        self.assertIn("KEYMOVE RESULT", log)

    def test_timeout_stops_and_does_not_retry(self):
        _, writes, _, auto, _, _ = self.run_ui([(.8, tap(4))], until=5.5, snapshots=False)
        self.assertEqual([data for _, data in writes if data.startswith(b"SNAP")], [b"SNAP 1\n"])
        self.assertTrue(any(4.7 < at < 5.2 and data == b"STOP\n" for at, data in writes))
        self.assertFalse(auto.frames)

    def test_release_required_duration_home_capture_and_hat(self):
        result, writes, _, auto, frames, _ = self.run_ui([
            (.7, [button(2)]), (.75, [button(2)]), (.8, [button(4)]), (.9, [button(4)]),
            (1.1, tap(5)), (1.8, [button(10)]), (1.9, [button(10)]),
            (2.2, [button(10)]), (2.5, [hat((0, 1))]), (2.55, [hat((0, 1))])], until=3)
        self.assertEqual(result, 0)
        self.assertEqual(auto.duration, 20)
        self.assertEqual(len([data for _, data in writes if data.startswith(b"KEYMOVE")]), 1)
        self.assertEqual(len([data for _, data in writes if data.startswith(b"MOVE")]), 1)
        self.assertEqual(len([data for _, data in writes if data.startswith(b"SNAP")]), 3)
        self.assertIn("Home (10): Play A->B", "\n".join(frames[-1][1]))

    def test_increment_duration_diagonals_and_cardinals(self):
        _, writes, _, auto, _, log = self.run_ui([
            (.7, tap(9) + tap(2)), (.8, [hat((1, 1))]),
            (1.0, [hat((0, 0)), hat((1, 0))])])
        self.assertFalse(any(data in (b"LEVEL\n", b"NORTH\n") for _, data in writes))
        self.assertEqual([data for _, data in writes if data.startswith(b"MOVE")], [b"MOVE 2 0 0\n"])
        self.assertEqual(auto.duration, 20)
        self.assertIn("Controller hat 0: (1, 1)", log)
        _, _, _, _, frames, log = self.run_ui([(.7, [hat((0, 1))])], dry_run=True)
        self.assertIn("AUTO_TX", log)
        self.assertTrue(any(any("Controller hat 0: (0, 1)" in row for row in rows) for _, rows in frames))

    def test_a_level_y_north_are_single_edge_requests_and_diagonals_do_nothing(self):
        _, writes, _, _, frames, _ = self.run_ui([
            (.7, [button(0)]), (.72, [button(0)]), (.9, [button(0, True)]),
            (1.3, [button(3)]), (1.32, [button(3)]), (1.5, [button(3, True)]),
            (1.9, [hat((1, 1))]), (2.0, [hat((0, 0))]),
            (2.1, [hat((-1, 1))]), (2.2, [hat((0, 0))]),
            (2.3, [hat((1, -1))]), (2.4, [hat((0, 0))]),
            (2.5, [hat((-1, -1))])], until=2.9)
        self.assertEqual([data for _, data in writes if data in (b"LEVEL\n", b"NORTH\n")], [b"LEVEL\n", b"NORTH\n"])
        self.assertEqual([data for at, data in writes if .69 <= at < .9 and data == b"STOP\n"], [b"STOP\n"])
        self.assertIn("A (0): LEVEL pitch", "\n".join(frames[-1][1]))

    def test_alignment_and_keyframe_sequences_return_to_manual_without_operator_rearm(self):
        for sequence in (("play",), ("level",), ("north",), ("level","play"), ("north","play"),
                         ("play","level"), ("level","north"), ("north","level"), ("level","north","level","north")):
            with self.subTest(sequence=sequence):
                actions = [(.8, tap(4)), (1.4, tap(5))]
                for index, action in enumerate(sequence):
                    event = {"level": tap(0), "north": tap(3), "play": tap(10)}[action]
                    actions.append((2.0 + index * .8, event))
                manual_at = 2.0 + len(sequence)*.8
                actions.append((manual_at, lambda port: port.axes.__setitem__(1, -.8)))
                result, writes, _, auto, _, _ = self.run_ui(actions, until=manual_at+.4)
                self.assertEqual(result, 0)
                expected = [{"level": b"LEVEL", "north": b"NORTH", "play": b"KEYMOVE"}[action] for action in sequence]
                actual = [data.split()[0] for _,data in writes if data.split()[0] in (b"LEVEL",b"NORTH",b"KEYMOVE")]
                self.assertEqual(actual, expected)
                self.assertEqual(len(auto.frames), 2)
                self.assertTrue(any(at>=manual_at and data==b"JOG 0 665 0\n" for at,data in writes))
                self.assertFalse(any(data==b"X\n" for _,data in writes))

    def test_deliberate_sticks_take_over_alignment_and_raw_autonomous_then_actions_still_work(self):
        for request in ("LEVEL", "NORTH", "POSE 290 -40 300", "MOVE 0 1 0", "KEYMOVE 9 42 101 -202 303 5000"):
            with self.subTest(request=request):
                actions = [(.8,tap(4)), (1.4,tap(5))]
                if request in ("LEVEL","NORTH"):
                    actions.append((2.0, tap(0) if request=="LEVEL" else tap(3)))
                else:
                    actions += [(1.9,[key(pygame.K_F2)]), (2.0,[pygame.event.Event(pygame.TEXTINPUT,text=request),key(pygame.K_RETURN)])]
                actions += [(2.1,lambda port: port.axes.__setitem__(1,-.8)),
                            (2.4,lambda port: port.axes.__setitem__(1,0)), (3.0,tap(0)), (3.8,tap(10))]
                result,writes,session,auto,_,_=self.run_ui(actions,until=4.6)
                self.assertEqual(result,0)
                self.assertFalse(session.raw_mode)
                self.assertTrue(any(2.1<=at<2.3 and data==b"STOP\n" for at,data in writes))
                self.assertTrue(any(2.1<at<2.3 and data==b"JOG 0 665 0\n" for at,data in writes))
                self.assertTrue(any(at>=3 and data==b"LEVEL\n" for at,data in writes))
                self.assertTrue(any(at>=3.8 and data.startswith(b"KEYMOVE ") for at,data in writes))
                self.assertEqual(len(auto.frames),2)
                self.assertFalse(any(data==b"X\n" for _,data in writes))

    def test_sensor_failure_completion_releases_manual_and_keyframes(self):
        for request in (tap(0), tap(3)):
            with self.subTest(request=request):
                actions=[(.8,tap(4)),(1.4,tap(5)),(1.9,lambda port:setattr(port,"outcome","STOPPED")),
                         (2.0,request), (2.8,lambda port:port.axes.__setitem__(1,-.8)),
                         (3.0,lambda port:port.axes.__setitem__(1,0)),
                         (3.4,lambda port:setattr(port,"outcome","PASS")), (3.6,tap(10))]
                result,writes,_,auto,_,_=self.run_ui(actions,until=4.4)
                self.assertEqual(result,0)
                self.assertTrue(any(2.8<at<3 and data==b"JOG 0 665 0\n" for at,data in writes))
                self.assertTrue(any(at>=3.6 and data.startswith(b"KEYMOVE ") for at,data in writes))
                self.assertEqual(len(auto.frames),2)

    def test_stop_and_abort_take_priority_over_alignment_buttons(self):
        for safety in (key(pygame.K_SPACE),key(pygame.K_F12),button(1),key(pygame.K_x)):
            with self.subTest(safety=safety):
                _,writes,_,_,_,_=self.run_ui([(.8,tap(0)+tap(3)+[safety])])
                self.assertFalse(any(data in (b"LEVEL\n",b"NORTH\n") for _,data in writes))


if __name__ == "__main__":
    unittest.main()
