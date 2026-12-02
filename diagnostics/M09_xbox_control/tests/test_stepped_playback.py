"""Photo sequencing uses only correlated, stopped firmware waypoints."""
import unittest
from types import SimpleNamespace

from auto_control import AutoSession, Keyframe
from stepped_playback import CameraPreflight, PhotoSettings, SteppedPlayback
from keyframe_planner import MotionCapabilities, axis_feasible

CAPS = ("keymove_planner=1 keymove_speed_hz=2000/2400/2000 "
        "keymove_accel=2000/2400/2000 keymove_min_ms=1000 keymove_max_ms=60000")


class PhotoPlaybackTests(unittest.TestCase):
    def start(self, settings=PhotoSettings(), *, prepare=True, current=(10, -20, 30)):
        auto = AutoSession()
        auto.frames = {"A": Keyframe(42, (10, -20, 30), "0", "0"),
                       "B": Keyframe(42, (91, -103, 71), "0", "0")}
        auto.epoch = 42
        auto.photo_settings = settings
        self.assertEqual(auto.request("play_stepped", 0, True), b"STOP\n")
        auto.receive("M09 READY", .1)
        self.assertTrue(auto.frame(.2).startswith(b"SNAP "))
        yaw, pitch, carriage = current
        auto.receive(f"KEYFRAME_SNAPSHOT id={auto.pending_id} epoch=42 yaw_steps={yaw} pitch_steps={pitch} carriage_steps={carriage} {CAPS}", .3)
        if prepare and not settings.dry_run:
            self.prepare(auto)
        return auto

    def prepare(self, auto, error=""):
        self.assertEqual(auto.phase, "PHOTO_PREFLIGHT")
        self.assertIsNone(auto.frame(.31))
        request, = auto.take_camera_events()
        self.assertIsInstance(request, CameraPreflight)
        self.assertTrue(auto.camera_prepared(request, .32, object(), error))

    def test_camera_preflight_rejection_never_sends_automatic_motion(self):
        auto = self.start(prepare=False, current=(91, -103, 71))
        self.prepare(auto, "Destination unavailable")
        self.assertIn("Destination unavailable", auto.note)
        auto.receive("M09 READY", .35)  # Buffered READY must not acknowledge unsent STOP.
        self.assertEqual(auto.phase, "FINISH_WAIT")
        self.assertEqual(auto.frame(.4), b"STOP\n")
        self.assertIsNone(auto.stepped)
        auto.receive("M09 READY", 5.4)  # Idle periodic READY can take five seconds.
        self.assertEqual(auto.phase, "READY")
        auto.cancel(5.5)
        self.assertIn("Destination unavailable", auto.photo_error)

    def test_missing_preflight_result_times_out_and_recovers_on_ready(self):
        auto = self.start(prepare=False)
        deadline = auto.camera_deadline
        request, = auto.take_camera_events()
        auto.receive("M09 READY", deadline)
        self.assertEqual(auto.frame(deadline), b"STOP\n")
        self.assertIn("preflight timed out", auto.photo_error)
        self.assertIn("A", auto.frames)
        self.assertFalse(auto.camera_prepared(request, deadline + .01, object()))
        auto.receive("M09 READY", deadline + .1)
        self.assertEqual(auto.phase, "READY")
        self.assertTrue(auto.consume_manual_rearm_required())

    def test_readout_releases_motion_while_verification_blocks_next_shutter(self):
        auto = self.start(PhotoSettings(2, 0, .2))
        self.arrive(auto, .4)
        auto.frame(.71)
        first, = auto.take_camera_events()
        auto.camera_update(SimpleNamespace(request=first, event="shutter_command_returned", detail="OK", at=.8), .8)
        self.assertEqual(auto.phase, "PHOTO_CAPTURE")
        auto.camera_update(SimpleNamespace(request=first, event="download_started", detail="USB", at=.85), .85)
        self.assertIsNone(auto.frame(.86))
        self.assertEqual(auto.phase, "PHOTO_CAPTURE")
        auto.camera_update(SimpleNamespace(request=first, event="safe_to_move", detail="NEF seen", at=.9), .9)
        self.assertIsNone(auto.frame(1.09))
        self.arrive(auto, 1.11)
        auto.frame(1.42)
        self.assertEqual(auto.phase, "PHOTO_CAMERA_WAIT")
        self.assertEqual(auto.take_camera_events(), [])
        self.assertTrue(auto.camera_completed(first, 1.5))
        self.assertIn("Estimated sequence", auto.photo_estimate)
        self.assertIn("move=1.250s settle=0.010s camera_wait=0.000s post=0.210s total_cycle=1.100s", auto.photo_cycle)
        auto.frame(1.51)
        second, = auto.take_camera_events()
        self.assertEqual(second.segment, 2)
        auto.camera_update(SimpleNamespace(request=second, event="safe_to_move", detail="NEF seen", at=1.6), 1.6)
        auto.frame(1.82)
        self.assertEqual(auto.phase, "PHOTO_DRAIN")
        self.assertTrue(auto.camera_completed(second, 2.0))
        auto.frame(2.01)
        self.assertEqual(auto.phase, "READY")
        self.assertEqual(auto.photo_counts, (2, 2, 2))

    def test_transfer_failure_stops_an_overlapping_move(self):
        auto = self.start(PhotoSettings(2, 0, 0))
        self.arrive(auto, .4)
        auto.frame(.71)
        first, = auto.take_camera_events()
        auto.camera_update(SimpleNamespace(request=first, event="safe_to_move", detail="NEF seen", at=.8), .8)
        self.assertTrue(auto.frame(.81).startswith(b"KEYMOVE "))
        self.assertTrue(auto.camera_completed(first, .9, "Photo destination became unavailable"))
        self.assertEqual(auto.frame(.91), b"STOP\n")
        self.assertTrue(auto.consume_manual_rearm_required())
        self.assertFalse(auto.camera_completed(first, .92))

    def arrive(self, auto, now, elapsed_ms=1250):
        command = auto.frame(now)
        self.assertTrue(command.startswith(b"KEYMOVE "))
        fields = command.decode().split()
        ident, epoch, yaw, pitch, carriage = fields[1:6]
        auto.receive(f"KEYMOVE ACCEPTED id={ident}", now + .1)
        self.assertEqual(auto.take_camera_events(), [])
        auto.receive(f"KEYMOVE RESULT id={ident} status=PASS epoch={epoch} yaw_steps={yaw} pitch_steps={pitch} "
                     f"carriage_steps={carriage} elapsed_ms={elapsed_ms}", now + .2)
        self.assertEqual(auto.phase, "PHOTO_READY_WAIT")
        self.assertIsNone(auto.frame(now + .21))
        self.assertEqual(auto.take_camera_events(), [])
        auto.receive("M09 READY", now + .3)
        return tuple(map(int, (yaw, pitch, carriage)))

    def test_eight_stops_settle_expose_pause_and_exact_b(self):
        auto = self.start()
        now = .4
        expected = [(20, -30, 35), (30, -41, 40), (40, -51, 45),
                    (51, -62, 51), (61, -72, 56), (71, -82, 61),
                    (81, -93, 66), (91, -103, 71)]
        for segment, target in enumerate(expected, 1):
            self.assertEqual(self.arrive(auto, now), target)
            self.assertIsNone(auto.frame(now + 1.29))
            self.assertEqual(auto.take_camera_events(), [])
            self.assertIsNone(auto.frame(now + 1.31))
            events = auto.take_camera_events()
            self.assertEqual(len(events), 1)
            self.assertEqual((events[0].segment, events[0].segments, events[0].epoch, events[0].steps),
                             (segment, 8, 42, target))
            self.assertIsNone(auto.frame(now + 1.8))
            self.assertEqual(auto.take_camera_events(), [])
            self.assertEqual(auto.phase, "PHOTO_CAPTURE")
            self.assertTrue(auto.camera_completed(events[0], now + 1.81))
            self.assertIsNone(auto.frame(now + 2.30))
            now += 2.32
        self.assertIsNone(auto.frame(now))
        self.assertEqual(auto.phase, "READY")
        self.assertFalse(auto.busy)

    def test_dry_run_uses_short_three_axis_moves_and_configured_exposure(self):
        auto = self.start(PhotoSettings(8, .125, .25, dry_run=True, exposure_seconds=.5))
        self.assertIn("effective 10.000s; with simulated photo delays 17.000s", auto.photo_timing)
        now = .4
        previous = auto.frames["A"].steps
        for segment in range(1, 9):
            self.assertEqual(auto.stepped.segment_ms, 1250)
            waypoint = self.arrive(auto, now, elapsed_ms=1250 + segment)
            self.assertTrue(all(a != b for a, b in zip(previous, waypoint)))
            previous = waypoint
            exposure_at = auto.settle_until
            self.assertIsNone(auto.frame(exposure_at - .001))
            self.assertEqual(auto.phase, "PHOTO_SETTLE")
            self.assertIsNone(auto.frame(exposure_at))
            self.assertEqual(auto.phase, "PHOTO_CAPTURE")
            self.assertEqual(auto.take_camera_events(), [])
            self.assertIsNone(auto.frame(exposure_at + .499))
            self.assertEqual(auto.photo_progress, f"Dry Run: Simulated photo {segment - 1} of 8")
            self.assertIsNone(auto.frame(exposure_at + .5))
            self.assertEqual(auto.phase, "PHOTO_POST")
            self.assertEqual(auto.photo_progress, f"Dry Run: Simulated photo {segment} of 8")
            self.assertIsNone(auto.frame(exposure_at + .749))
            now = exposure_at + .75
        self.assertEqual(previous, auto.frames["B"].steps)
        self.assertIsNone(auto.frame(now))
        self.assertEqual(auto.phase, "READY")
        self.assertIn("10.036s (8/8 completed moves timed)", auto.photo_actual)
        self.assertIn("Simulated 8 of 8 photos", auto.note)

    def test_dry_run_motion_rejection_clears_capture_and_requires_rearm(self):
        auto = self.start(PhotoSettings(dry_run=True, exposure_seconds=.5))
        auto.frame(.4)
        auto.receive(f"KEYMOVE REJECTED id={auto.pending_id} reason=previous motor stop still pending", .5)
        auto.receive("M09 READY", .6)
        self.assertTrue(auto.consume_manual_rearm_required())
        self.assertIsNone(auto.stepped)
        self.assertIsNone(auto.frame(2))
        self.assertEqual(auto.take_camera_events(), [])
        self.assertEqual(auto.photo_progress, "Dry Run: Simulated photo 0 of 8")

    def test_zero_dry_run_delays_release_next_move_on_ready(self):
        auto = self.start(PhotoSettings(2, 0, 0, dry_run=True))
        self.arrive(auto, .4)
        self.assertTrue(auto.frame(auto.settle_until).startswith(b"KEYMOVE "))
        self.assertEqual(auto.photo_progress, "Dry Run: Simulated photo 1 of 2")
        self.assertEqual(auto.take_camera_events(), [])

    def test_stop_abort_and_takeover_discard_pending_photos(self):
        for phase in ("PHOTO_PREFLIGHT", "KEYMOVE_PREPARED", "KEYMOVE_ACTIVE", "PHOTO_READY_WAIT", "PHOTO_SETTLE",
                      "PHOTO_CAPTURE", "PHOTO_POST", "PHOTO_CAMERA_WAIT", "PHOTO_DRAIN"):
            for reason in ("STOP", "joystick takeover", "abort"):
                with self.subTest(phase=phase, reason=reason):
                    auto = self.start()
                    auto.phase = phase
                    auto.settle_until = 1
                    if reason == "abort":
                        auto.receive("M09 ABORTED", .5)
                    else:
                        auto.cancel(.5, reason)
                    auto.receive("M09 READY", .6)
                    self.assertIsNone(auto.frame(2))
                    self.assertEqual(auto.take_camera_events(), [])
                    self.assertIsNone(auto.stepped)

    def test_long_capture_does_not_advance_on_ready_or_elapsed_post_delay(self):
        auto = self.start(PhotoSettings(2, 0, .5))
        self.arrive(auto, .4)
        auto.frame(.71)
        event, = auto.take_camera_events()
        for now in range(1, 21):
            auto.receive("M09 READY", now)
            self.assertIsNone(auto.frame(now))
            self.assertEqual(auto.phase, "PHOTO_CAPTURE")
            self.assertEqual(auto.take_camera_events(), [])
        self.assertTrue(auto.camera_completed(event, 20))
        self.assertFalse(auto.camera_completed(event, 20.1))
        self.assertIsNone(auto.frame(20.49))
        self.assertTrue(auto.frame(20.5).startswith(b"KEYMOVE "))

    def test_failed_capture_stops_requires_rearm_and_never_advances(self):
        auto = self.start(PhotoSettings(2, 0, 0))
        self.arrive(auto, .4)
        auto.frame(.71)
        event, = auto.take_camera_events()
        self.assertTrue(auto.camera_completed(event, .8, "transfer timeout"))
        self.assertEqual(auto.frame(.81), b"STOP\n")
        self.assertTrue(auto.consume_manual_rearm_required())
        self.assertIsNone(auto.stepped)
        auto.receive("M09 READY", .9)
        self.assertIsNone(auto.frame(1))

    def test_canceled_and_prior_sequence_completions_are_ignored(self):
        auto = self.start(PhotoSettings(2, 0, 0))
        self.arrive(auto, .4)
        auto.frame(.71)
        old, = auto.take_camera_events()
        auto.cancel(.8)
        self.assertFalse(auto.camera_completed(old, .9))
        newer = self.start(PhotoSettings(2, 0, 0))
        self.arrive(newer, .4)
        newer.frame(.71)
        # Even equivalent fields from a different sequence are not its request.
        self.assertFalse(newer.camera_completed(old, .9))
        self.assertEqual(newer.phase, "PHOTO_CAPTURE")

    def test_capture_timeout_and_telemetry_loss_ignore_late_success(self):
        for telemetry in (True, False):
            auto = self.start(PhotoSettings(2, 0, 0))
            auto.camera_timeout = 5
            self.arrive(auto, .4)
            auto.frame(.71)
            event, = auto.take_camera_events()
            now = 10 if telemetry else 4
            if telemetry:
                auto.receive("M09 READY", now)
            self.assertEqual(auto.frame(now), b"STOP\n")
            self.assertFalse(auto.camera_completed(event, now + .1))
            self.assertTrue(auto.consume_manual_rearm_required())

    def test_wrong_endpoint_or_epoch_never_exposes(self):
        for suffix in ("epoch=42 yaw_steps=999 pitch_steps=-30 carriage_steps=35",
                       "epoch=43 yaw_steps=20 pitch_steps=-30 carriage_steps=35", ""):
            auto = self.start()
            auto.frame(.4)
            auto.receive(f"KEYMOVE RESULT id={auto.pending_id} status=PASS {suffix}", .5)
            auto.receive("M09 READY", .6)
            self.assertIsNone(auto.frame(2))
            self.assertEqual(auto.take_camera_events(), [])
            self.assertIsNone(auto.stepped)

    def test_telemetry_loss_cancels_during_photo_wait(self):
        auto = self.start(PhotoSettings(8, 10, 10))
        self.arrive(auto, .4)
        self.assertEqual(auto.frame(4), b"STOP\n")
        self.assertIsNone(auto.stepped)
        self.assertEqual(auto.take_camera_events(), [])

    def test_settings_limits_and_integer_endpoints(self):
        for args in ((0,), (65,), (1.5,), (True,), (8, -1), (8, float("nan")), (8, 1, 61),
                     (8, 0, 0, True, float("inf")), (8, 0, 0, True, -1)):
            with self.assertRaises(ValueError):
                PhotoSettings(*args)
        auto = self.start()
        plan = SteppedPlayback(auto.frames["A"], auto.frames["B"], PhotoSettings(64, 0, 0), 10)
        targets = []
        for _ in range(64):
            plan.last_target = plan.target()
            targets.append(plan.last_target)
            plan.trigger(0)
        self.assertEqual(targets[-1], auto.frames["B"].steps)
        self.assertTrue(all(b[0] >= a[0] and b[1] <= a[1] for a, b in zip(targets, targets[1:])))

    def test_rejected_or_failed_move_never_advances_and_requires_rearm(self):
        for result in ("REJECTED reason=axis=yaw requested_ms=1250 min_ms=1460 detail=duration too short",
                       "REJECTED reason=previous motor stop still pending", "RESULT status=FAILED",
                       "RESULT status=STOPPED"):
            auto = self.start()
            command = auto.frame(.4)
            ident = command.split()[1].decode()
            auto.receive(f"KEYMOVE {result} id={ident}", .5)
            self.assertIn(result, auto.note)
            auto.receive("M09 READY", .6)
            self.assertTrue(auto.consume_manual_rearm_required())
            self.assertIsNone(auto.frame(2))
            self.assertEqual(auto.take_camera_events(), [])
            self.assertIsNone(auto.stepped)

    def test_recorded_movement_is_extended_before_command_and_reported(self):
        auto = AutoSession()
        auto.epoch = 42
        auto.frames = {"A": Keyframe(42, (2992, 245, 4202), "", ""),
                       "B": Keyframe(42, (-5531, 726, -799), "", "")}
        auto.request("play_stepped", 0, True)
        auto.receive("M09 READY", .1)
        auto.frame(.2)
        auto.receive(f"KEYFRAME_SNAPSHOT id={auto.pending_id} epoch=42 yaw_steps=2992 pitch_steps=245 carriage_steps=4202 {CAPS}", .3)
        self.prepare(auto)
        command = auto.frame(.4).decode().split()
        self.assertEqual(tuple(map(int, command[3:6])), (1927, 305, 3577))
        self.assertEqual(int(command[6]), 1468)
        self.assertIn("Requested 10s motion; effective 11.747s", auto.photo_timing)
        self.assertIn("with photo delays 23.747s", auto.photo_timing)
        previous = auto.frames["A"].steps
        for n, duration in enumerate(auto.stepped.durations, 1):
            target = auto.stepped.target(n)
            for start, end, speed, acceleration in zip(previous, target, (2000, 2400, 2000), (2000, 2400, 2000)):
                self.assertTrue(axis_feasible(end-start, duration, speed, acceleration))
            previous = target
        self.assertEqual(previous, auto.frames["B"].steps)

    def test_old_or_bad_capabilities_fail_before_return_or_photo_motion(self):
        for caps in ("", CAPS.replace("planner=1", "planner=2"), CAPS.replace("2000/2400/2000", "0/2400/2000")):
            auto = AutoSession()
            auto.epoch = 42
            auto.frames = {"A": Keyframe(42, (0, 0, 0), "", ""),
                           "B": Keyframe(42, (100, 100, 100), "", "")}
            auto.request("play_stepped", 0, True)
            auto.receive("M09 READY", .1)
            auto.frame(.2)
            auto.receive(f"KEYFRAME_SNAPSHOT id={auto.pending_id} epoch=42 yaw_steps=10 pitch_steps=10 carriage_steps=10 {caps}", .3)
            self.assertIn("update firmware", auto.note)
            self.assertTrue(auto.consume_manual_rearm_required())
            self.assertIsNone(auto.frame(.4))

    def test_zero_motion_is_reported_without_inventing_motor_time(self):
        frame = Keyframe(42, (100, -200, 300), "", "")
        plan = SteppedPlayback(frame, frame, PhotoSettings(), 10)
        plan.plan(MotionCapabilities.from_snapshot(dict(word.split("=") for word in CAPS.split())))
        self.assertEqual(plan.segment_ms, 1250)
        self.assertIn("effective 0.000s; with photo delays 12.000s", plan.timing_summary())

    def test_unplannable_later_segment_cancels_before_first_move(self):
        auto = AutoSession()
        auto.epoch = 42
        auto.frames = {"A": Keyframe(42, (0, 0, 0), "", ""),
                       "B": Keyframe(42, (31, 0, 0), "", "")}
        auto.request("play_stepped", 0, True)
        auto.receive("M09 READY", .1)
        auto.frame(.2)
        # The first four-step segment is feasible at 1250 ms, but a later
        # three-step segment cannot meet the unchanged sparse-step rule.
        self.assertTrue(axis_feasible(4, 1250, 2000, 2000))
        auto.receive(f"KEYFRAME_SNAPSHOT id={auto.pending_id} epoch=42 yaw_steps=0 pitch_steps=0 carriage_steps=0 {CAPS}", .3)
        self.assertIn("No common photo duration", auto.note)
        self.assertTrue(auto.consume_manual_rearm_required())
        self.assertIsNone(auto.frame(.4))
        self.assertEqual(auto.take_camera_events(), [])


if __name__ == "__main__":
    unittest.main()
