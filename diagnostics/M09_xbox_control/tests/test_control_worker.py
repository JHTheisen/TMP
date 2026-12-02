"""Scheduler safety tests: no SDL, motors, or actual serial devices."""
import threading
import time
import unittest
from unittest import mock

from auto_control import AutoSession, Keyframe
from stepped_playback import SteppedPlayback, PhotoSettings
from control_worker import ControlWorker
from encoder_setup import EncoderSetup
from xbox_control import ManualSession
from nikon_camera import CameraWorker, CaptureResult


class Port:
    def __init__(self):
        self.rx = b""
        self.writes = []
        self.owners = set()
        self.fail = False
        self.silent = False
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, size):
        self.owners.add(threading.get_ident())
        if self.fail:
            raise OSError("link lost")
        data, self.rx = self.rx[:size], self.rx[size:]
        return data

    def write(self, data):
        self.owners.add(threading.get_ident())
        self.writes.append(data)
        if data == b"STATUS\n" and not self.silent:
            self.rx += b"M09 BUSY\n"
        return len(data)

    def close(self):
        self.owners.add(threading.get_ident())
        self.closed = True


class WorkerTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.port = Port()
        self.session = ManualSession()
        self.auto = AutoSession()
        self.safety = None
        self.worker = ControlWorker(self.port, self.session, self.auto, EncoderSetup(),
                                    mock.Mock(), clock=lambda: self.now,
                                    safety_input=lambda: self.safety)
        self.addCleanup(self.worker.close)
        self.worker.synchronize()

    def tracking(self):
        with self.worker.transaction():
            self.auto.action = "celestial"
            self.auto.phase = "CELESTIAL_TRACK"
            self.auto.last_rx = self.now
            self.auto.pending_id = 1
            self.auto.celestial = mock.Mock()
            self.auto.celestial.update.return_value = None

    def test_serial_has_one_owner_including_shutdown(self):
        self.worker.send(b"STATUS\n")
        self.worker.synchronize()
        self.worker.close()
        self.assertTrue(self.port.closed)
        self.assertEqual(self.port.owners, {self.worker.thread.ident})
        self.assertNotIn(threading.get_ident(), self.port.owners)

    def test_stop_barrier_discards_unsent_motion(self):
        with self.worker.transaction():
            self.worker.send(b"JOG 100 0 0\n")
            self.worker.send(b"STOP\n")
        self.worker.synchronize()
        self.assertNotIn(b"JOG 100 0 0\n", self.port.writes)
        self.assertIn(b"STOP\n", self.port.writes)
        with self.worker.transaction():
            self.worker.send(b"JOG 200 0 0\n")
            self.worker.send(b"X\n")
            self.session.receive("M09 ABORTED", self.now)
            self.port.rx += b"M09 MANUAL\n"  # Buffered before the operator pressed B.
            self.worker.send(b"STOP\n")
        self.worker.synchronize()
        self.assertNotIn(b"JOG 200 0 0\n", self.port.writes)
        self.assertEqual(self.port.writes[-2:], [b"X\n", b"STOP\n"])

    def test_expired_commands_stop_without_replay(self):
        with self.worker.transaction():
            self.worker.send(b"POSE 10 5 0\n")
            self.now += .3
        self.worker.synchronize()
        self.assertNotIn(b"POSE 10 5 0\n", self.port.writes)
        self.assertIn(b"STOP\n", self.port.writes)
        self.assertEqual(self.session.state, "idle")

    def test_unsent_live_jog_is_replaced_without_reordering_raw_commands(self):
        with self.worker.transaction():
            self.worker.send(b"JOG 5 0 0\n", raw_command=True)
            self.worker.send(b"JOG 100 0 0\n")
            self.worker.send(b"JOG 0 0 0\n")
        self.worker.synchronize()
        self.assertEqual([data for data in self.port.writes if data.startswith(b"JOG ")],
                         [b"JOG 5 0 0\n", b"JOG 0 0 0\n"])

    def test_new_jog_does_not_revive_an_expired_queue(self):
        with self.worker.transaction():
            self.worker.send(b"JOG 100 0 0\n", created_at=self.now - .3)
            self.worker.send(b"JOG -100 0 0\n")
        self.worker.synchronize()
        self.assertFalse(any(data.startswith(b"JOG ") for data in self.port.writes))
        self.assertIn(b"STOP\n", self.port.writes)

    def test_manual_rejection_discards_jog_queued_in_the_same_pass(self):
        with self.worker.transaction():
            self.session.state = "active"
            self.worker.send(b"JOG 100 0 0\n")
            self.port.rx += b"MANUAL REJECTED: bad input\n"
        self.worker.synchronize()
        self.assertNotIn(b"JOG 100 0 0\n", self.port.writes)
        self.assertEqual(self.session.state, "idle")
        self.assertTrue(self.session.pending_stop)

    def test_gui_pause_does_not_replay_manual_velocity(self):
        with self.worker.transaction():
            self.session.state = "active"
        self.now += .3
        self.worker.synchronize()
        self.assertEqual(self.session.state, "idle")
        self.assertEqual(self.port.writes.count(b"STOP\n"), 1)
        self.now += .3
        self.worker.synchronize()
        self.assertEqual(self.port.writes.count(b"STOP\n"), 1)

    def test_loss_of_telemetry_still_disarms_tracking(self):
        self.port.silent = True
        self.worker.synchronize()  # Drain any previous STATUS reply first.
        self.tracking()
        self.now += 3.1
        self.worker.synchronize()
        self.assertEqual(self.auto.phase, "FAULT")
        self.assertTrue(self.auto.consume_manual_rearm_required())
        self.assertIn(b"STOP\n", self.port.writes)

    def test_read_failure_ends_owner_and_never_replays_commands(self):
        self.tracking()
        with self.worker.transaction():
            self.port.fail = True
            self.worker.send(b"CELESTIAL_UPDATE 1 2 10 5\n")
        self.worker.thread.join(1)
        self.assertFalse(self.worker.thread.is_alive())
        self.assertTrue(self.port.closed)
        self.assertNotIn(b"CELESTIAL_UPDATE 1 2 10 5\n", self.port.writes)
        with self.assertRaisesRegex(RuntimeError, "link lost"):
            self.worker.send(b"JOG 10 0 0\n")

    def test_photo_rejection_discards_queued_jog_and_does_not_trigger_or_retry(self):
        with self.worker.transaction():
            frame = Keyframe(42, (0, 0, 0), "", "")
            self.auto.stepped = SteppedPlayback(frame, frame, PhotoSettings(), 10)
            self.auto.action, self.auto.purpose = "play_stepped", "photo"
            self.auto.phase, self.auto.pending_id = "KEYMOVE_PENDING", 8
            self.auto.last_rx = self.now
            self.worker.send(b"JOG 100 0 0\n")
            self.port.rx += b"KEYMOVE REJECTED id=8 reason=axis=yaw min_ms=1460\nM09 READY\n"
        self.worker.synchronize()
        self.assertNotIn(b"JOG 100 0 0\n", self.port.writes)
        self.assertFalse(any(command.startswith(b"KEYMOVE") for command in self.port.writes))
        self.assertEqual(self.auto.take_camera_events(), [])
        self.assertTrue(self.auto.consume_manual_rearm_required())

    def test_firmware_abort_invalidates_queued_motion(self):
        self.tracking()
        with self.worker.transaction():
            self.worker.send(b"CELESTIAL_UPDATE 1 2 10 5\n")
            self.port.rx += b"M09 ABORTED\n"
        self.worker.synchronize()
        self.assertNotIn(b"CELESTIAL_UPDATE 1 2 10 5\n", self.port.writes)
        self.assertEqual(self.auto.phase, "FAULT")

    def test_short_serial_write_is_terminal(self):
        self.tracking()
        with self.worker.transaction():
            self.port.write = mock.Mock(return_value=1)
            self.worker.send(b"CELESTIAL_UPDATE 1 2 10 5\n")
        self.worker.thread.join(1)
        self.assertFalse(self.worker.thread.is_alive())
        self.assertTrue(self.port.closed)
        self.assertIsNone(self.auto.action)
        with self.assertRaisesRegex(RuntimeError, "Incomplete serial write"):
            self.worker.synchronize()

    def photo_ready(self, camera):
        with self.worker.transaction():
            frame = Keyframe(42, (0, 0, 0), "", "")
            self.auto.stepped = SteppedPlayback(frame, frame, PhotoSettings(1, 0, .5), 10)
            self.auto.stepped.last_target = frame.steps
            self.auto.action, self.auto.purpose = "play_stepped", "photo"
            self.auto.phase = "PHOTO_SETTLE"
            self.auto.settle_until = self.auto.last_rx = self.now
            self.worker.camera = camera
        self.worker.synchronize()

    def test_camera_blocks_only_its_worker_while_serial_status_and_abort_continue(self):
        entered, release = threading.Event(), threading.Event()
        canceled = []
        class Backend:
            def capture(self, request, token):
                canceled.append(token)
                entered.set()
                release.wait(2)
                return CaptureResult(request, images=("fixture.nef",))
        camera = CameraWorker(Backend())
        self.addCleanup(release.set)
        self.photo_ready(camera)
        self.assertTrue(entered.wait(1))
        statuses = self.port.writes.count(b"STATUS\n")
        for _ in range(8):
            self.now += .6
            self.worker.synchronize()
        self.assertGreater(self.port.writes.count(b"STATUS\n"), statuses)
        self.assertEqual(self.auto.phase, "PHOTO_CAPTURE")
        self.assertFalse(any(command.startswith(b"KEYMOVE") for command in self.port.writes))
        self.safety = "abort"
        self.worker.synchronize()
        self.assertIn(b"X\n", self.port.writes)
        self.assertEqual(self.auto.phase, "FAULT")
        self.assertTrue(canceled[0].is_set())
        release.set()
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            self.worker.synchronize()
            if any(call.args[0] == "CAMERA_RESULT" for call in self.worker.log.event.call_args_list):
                break
            time.sleep(.005)
        self.assertTrue(any(call.args[0] == "CAMERA_RESULT" and "accepted=False" in call.args[1]
                            for call in self.worker.log.event.call_args_list))
        self.assertEqual(self.auto.phase, "FAULT")
        self.assertFalse(any(command.startswith(b"KEYMOVE") for command in self.port.writes))

    def test_missing_camera_fails_photo_only_and_sends_stop(self):
        self.photo_ready(None)
        self.worker.synchronize()
        self.assertIsNone(self.auto.stepped)
        self.assertTrue(self.auto.consume_manual_rearm_required())
        self.assertIn(b"STOP\n", self.port.writes)
        self.assertIsNone(self.worker.error)

    def test_stop_cancels_pending_camera_immediately(self):
        camera = mock.Mock()
        camera.poll.return_value = None
        camera.poll_progress.return_value = ()
        camera.submit.return_value = True
        self.photo_ready(camera)
        event = self.worker.camera_event
        self.assertIsNotNone(event)
        self.worker.send(b"STOP\n")
        camera.cancel.assert_called_with(event)
        self.assertIsNone(self.auto.camera_pending)
        self.worker.synchronize()
        self.assertIn(b"STOP\n", self.port.writes)
        self.assertTrue(self.worker.camera_motion_held)
        self.worker.send(b"JOG 100 0 0\n")
        self.worker.synchronize()
        self.assertNotIn(b"JOG 100 0 0\n", self.port.writes)

    def test_independent_neutral_takeover_and_b_abort_during_gui_pause(self):
        self.tracking()
        self.now += 1
        self.worker.synchronize()
        self.assertEqual(self.auto.phase, "CELESTIAL_TRACK")
        self.safety = "takeover"
        self.worker.synchronize()
        self.assertIsNone(self.auto.action)
        self.assertTrue(self.worker.native_takeover)
        self.assertIn(b"STOP\n", self.port.writes)
        self.safety = "abort"
        self.worker.synchronize()
        self.assertIn(b"X\n", self.port.writes)
        self.assertEqual(self.session.state, "fault")
        self.assertFalse(any(data.startswith(b"JOG") for data in self.port.writes))
