"""Camera I/O is mocked: never starts DCC, connects USB, or takes a photograph."""
import json
from pathlib import Path
import subprocess
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace
from unittest import mock

from nikon_camera import NikonCamera, CameraWorker, CaptureResult
import nikon_z6_test as diagnostic


class NikonAdapterTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.cancel = threading.Event()
        self.request = object()
        self.camera = NikonCamera(self.tmp.name)
        self.responses = {"list cameras": "3009376", "get camera": "3009376",
                          "list camera": "camera.shutterspeed=2.5s\ncamera.isonumber=100"}
        self.devices = {"devices": [{"Status": "OK", "InstanceId": r"USB\VID_04B0&PID_0443\0000003009376"}]}
        self.patches = [mock.patch.object(diagnostic, "find_executable", return_value=Path("CameraControlRemoteCmd.exe")),
                        mock.patch.object(diagnostic, "inventory", return_value=self.devices),
                        mock.patch.object(diagnostic, "remote", side_effect=lambda exe, cmd, records, **kw: self.responses[cmd]),
                        mock.patch.object(diagnostic, "capture_once", side_effect=self.capture)]
        self.find, self.inventory, self.remote, self.shutter = [p.start() for p in self.patches]
        for p in self.patches:
            self.addCleanup(p.stop)

    def capture(self, command, folder, timeout, report, **kwargs):
        report.update(status="CAPTURE_VERIFIED", images=[{"path": str(folder / "capture.nef")}],
                      shutter_command_attempted=True)

    def test_verified_mechanism_only_noaf_and_unique_output(self):
        first = self.camera.capture(self.request, self.cancel)
        second = self.camera.capture(object(), self.cancel)
        self.assertFalse(first.error)
        self.assertTrue(first.images)
        self.assertNotEqual(first.report_path, second.report_path)
        self.assertEqual(self.shutter.call_count, 2)
        args, kwargs = self.shutter.call_args
        self.assertEqual(args[0][1], "/c")
        self.assertTrue(args[0][2].startswith("capturenoaf "))
        self.assertEqual(args[0][3:], ["/clean"])
        self.assertIs(kwargs["canceled"], self.cancel)
        self.assertEqual([c.args[1] for c in self.remote.call_args_list],
                         ["list cameras", "get camera", "list camera"] * 2)
        self.assertEqual(json.loads(Path(first.report_path).read_text())["status"], "CAPTURE_VERIFIED")

    def test_wrong_camera_or_bulb_does_not_trigger(self):
        for responses in ({"get camera": "other"}, {"list cameras": "3009376\n0003009376"},
                          {"list camera": "camera.shutterspeed=Bulb"},
                          {"list camera": "camera.shutterspeed=Time"}, {"list camera": ""}):
            with self.subTest(responses=responses):
                original = dict(self.responses)
                self.responses.update(responses)
                result = self.camera.capture(self.request, self.cancel)
                self.assertTrue(result.error)
                self.shutter.assert_not_called()
                self.responses = original

    def test_missing_utility_or_usb_camera_is_local_camera_failure(self):
        self.find.return_value = None
        self.assertIn("not found", self.camera.capture(self.request, self.cancel).error)
        self.inventory.assert_not_called()
        self.find.return_value = Path("fake.exe")
        self.devices["devices"] = []
        self.assertIn("healthy original", self.camera.capture(self.request, self.cancel).error)
        self.shutter.assert_not_called()

    def test_cancel_during_preflight_never_dispatches_shutter(self):
        def inventory(**kwargs):
            self.cancel.set()
            return self.devices
        self.inventory.side_effect = inventory
        self.assertIn("canceled", self.camera.capture(self.request, self.cancel).error)
        self.remote.assert_not_called()
        self.shutter.assert_not_called()

    def test_unverified_capture_or_utility_timeout_never_retries(self):
        def unverified(command, folder, timeout, report, **kwargs):
            report.update(status="CAPTURE_UNVERIFIED", shutter_command_attempted=True)
        self.shutter.side_effect = unverified
        self.assertIn("not confirmed", self.camera.capture(self.request, self.cancel).error)
        self.shutter.assert_called_once()
        self.shutter.reset_mock()
        self.remote.side_effect = TimeoutError("pipe timeout")
        self.assertIn("pipe timeout", self.camera.capture(self.request, self.cancel).error)
        self.shutter.assert_not_called()

    def test_quoted_scalar_from_installed_dcc_is_decoded(self):
        self.patches[2].stop()
        with mock.patch.object(diagnostic, "run", return_value={
                "returncode": 0, "stdout": 'digiCamControl remote command line utility running\n\n"3009376"\n',
                "stderr": ""}):
            self.assertEqual(diagnostic.remote(Path("fake.exe"), "get camera", []), "3009376")

    def test_capture_once_checks_cancel_before_process_creation(self):
        self.patches[3].stop()
        self.cancel.set()
        with mock.patch.object(diagnostic.subprocess, "Popen") as process:
            with self.assertRaisesRegex(RuntimeError, "canceled before shutter"):
                diagnostic.capture_once(["fake.exe"], Path(self.tmp.name), 1, {}, canceled=self.cancel)
            process.assert_not_called()


class CameraWorkerTests(unittest.TestCase):
    def test_blocking_camera_does_not_block_submit_cancel_close_or_allow_overlap(self):
        entered, release = threading.Event(), threading.Event()
        seen = []
        class Backend:
            def capture(self, request, canceled):
                seen.append((threading.get_ident(), canceled))
                entered.set()
                release.wait(2)
                return CaptureResult(request, images=("fixture.nef",))
        worker = CameraWorker(Backend())
        self.addCleanup(release.set)
        self.addCleanup(worker.close)
        request = object()
        self.assertTrue(worker.submit(request))
        self.assertTrue(entered.wait(1))
        self.assertNotEqual(seen[0][0], threading.get_ident())
        self.assertIsNone(worker.poll())
        self.assertFalse(worker.submit(object()))
        worker.cancel(request)
        self.assertTrue(seen[0][1].is_set())
        self.assertFalse(worker.submit(object()))  # canceled job must drain first
        started = time.monotonic()
        worker.close()
        self.assertLess(time.monotonic() - started, .2)
        release.set()
        deadline = time.monotonic() + 1
        result = None
        while result is None and time.monotonic() < deadline:
            result = worker.poll()
            time.sleep(.005)
        self.assertIs(result.request, request)
        self.assertFalse(worker.submit(object()))


class NikonPhotoSessionTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.camera = NikonCamera(self.root, timeout=5)
        self.cancel = threading.Event()
        self.request = SimpleNamespace(destination=str(self.root), segments=2)
        self.responses = {"list cameras": "00042\nsd-card", "get camera": "42", "get lastcaptured": "manual.nef",
                          "list camera": "camera.shutterspeed=1/5\ncamera.compressionsetting=RAW",
                          "get transfer": "Save to PC only", "list property": "property.delay=0",
                          "list session": ("session.asksavepath=False\nsession.allowoverwrite=False\n"
                                           "session.useoriginalfilename=False")}
        inventory = {"devices": [{"Status": "OK", "InstanceId": r"USB\VID_04B0&PID_0443\00042"}],
                     "clients": ["CameraControl"]}
        for name, options in (("find_executable", {"return_value": self.root / "CameraControlRemoteCmd.exe"}),
                              ("inventory", {"return_value": inventory}),
                              ("remote", {"side_effect": self.remote})):
            patch = mock.patch.object(diagnostic, name, **options)
            setattr(self, name + "_mock", patch.start())
            self.addCleanup(patch.stop)

    def remote(self, executable, command, records, **kwargs):
        return self.responses[command]

    def prepare(self):
        return self.camera.prepare(self.request, self.cancel, lambda *args: None)

    def test_preflight_ignores_unrelated_entry_and_normalizes_padding(self):
        result = self.prepare()
        self.assertFalse(result.error)
        self.assertEqual(result.session.serial, "42")

    def test_preflight_selects_exact_listed_serial_and_checks_readback(self):
        self.responses["get camera"] = "sd-card"
        self.responses["set camera 00042"] = ""
        self.assertIn("current selection 'sd-card'", self.prepare().error)
        self.remote_mock.assert_any_call(mock.ANY, "set camera 00042", mock.ANY, timeout=mock.ANY)

        def select(exe, command, records, **kwargs):
            if command == "set camera 00042":
                self.responses["get camera"] = "42"
            return self.remote(exe, command, records, **kwargs)

        self.remote_mock.side_effect = select
        self.assertFalse(self.prepare().error)

    def test_preflight_rejects_ambiguous_or_missing_z6_and_unsafe_route(self):
        for reply in ("42\n00042", "sd-card"):
            with self.subTest(reply=reply):
                self.responses["list cameras"] = reply
                self.assertIn("Expected one", self.prepare().error)
        self.responses["list cameras"] = "42"
        self.responses["list session"] = self.responses["list session"].replace("False", "True", 1)
        self.assertIn("asksavepath", self.prepare().error)

    def test_preflight_distinguishes_unavailable_executable_and_pipe_timeout(self):
        self.remote_mock.side_effect = subprocess.TimeoutExpired("test", 3)
        error = self.prepare().error
        self.assertIn("TimeoutError", error)
        self.assertIn("Use named pipe", error)
        self.find_executable_mock.return_value = None
        self.assertIn("not found", self.prepare().error)

    def test_shutter_failure_and_missing_or_bad_nef_are_actionable(self):
        session = self.prepare().session
        for shot, (fields, expected_error) in enumerate((
                ({"remote_command_error": "Error Nikon busy"}, "Nikon busy"),
                ({}, "exposure or image evidence"),
                ({"camera_object_observed": True}, "download or verification timed out"),
                ({"file_verification_errors": {"file": "Image too small"}}, "Image too small")), 1):
            with self.subTest(fields=fields):
                self.responses["get lastcaptured"] = "manual.nef" if shot == 1 else f"IMG_{shot - 1:04d}.NEF"

                def failure(command, folder, timeout, report, **kwargs):
                    report.update(status="CAPTURE_UNVERIFIED", shutter_command_attempted=True, **fields)

                with mock.patch.object(diagnostic, "capture_once", side_effect=failure) as capture:
                    result = self.camera.capture_waypoint(SimpleNamespace(segment=shot), self.cancel, session, lambda *args: None)
                self.assertIn(expected_error, result.error)
                self.assertFalse(result.images)
                capture.assert_called_once()

    def test_repeat_run_disambiguates_the_previous_lastcaptured_basename(self):
        self.responses["get lastcaptured"] = "img_0001.nef"
        session = self.prepare().session
        seen = []

        def capture(command, folder, timeout, report, *, expected, **kwargs):
            self.assertEqual(command[2], "capturenoaf " + str(expected.with_suffix("")))
            seen.append(expected.name)
            self.responses["get lastcaptured"] = expected.name
            report.update(status="CAPTURE_VERIFIED", images=[{"path": str(expected)}], shutter_command_attempted=True)

        with mock.patch.object(diagnostic, "capture_once", side_effect=capture):
            for shot in (1, 2):
                result = self.camera.capture_waypoint(SimpleNamespace(segment=shot), self.cancel, session, lambda *args: None)
                self.assertFalse(result.error)
        self.assertTrue(seen[0].startswith("IMG_0001_"))
        self.assertEqual(seen[1], "IMG_0002.NEF")

    def test_only_fresh_expected_nef_and_transfer_trace_release_before_verification(self):
        for transfer in (True, False):
            with self.subTest(transfer=transfer), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                shot = root / "IMG_0001.NEF"
                log = root / "app.log"
                log.write_text("2026-11-28 old Photo transfer done.\n", encoding="utf-8")
                now = [0.0]

                def shutter(*args, **kwargs):
                    if transfer:
                        with log.open("a", encoding="utf-8") as recording:
                            recording.write("CONST_Event_ObjectAddedInSdramC101 L:\nPhoto transfer begin\n")
                    return SimpleNamespace(poll=lambda: 0, returncode=0)

                def sleep(seconds):
                    now[0] += seconds
                    if now[0] >= 1 and not shot.exists():
                        self.assertNotIn("safe_to_move", events)
                        if transfer:
                            with log.open("a", encoding="utf-8") as recording:
                                recording.write("Transfer time : .900\n")
                        shot.write_bytes(b"II*\x00" + b"raw" * 1000)

                events, report = [], {}
                with mock.patch.object(diagnostic, "DEFAULT_DCC_LOG", log), \
                        mock.patch.object(diagnostic.subprocess, "Popen", side_effect=shutter), \
                        mock.patch.object(diagnostic.time, "perf_counter", side_effect=lambda: now[0]), \
                        mock.patch.object(diagnostic.time, "sleep", side_effect=sleep), \
                        mock.patch.object(diagnostic, "image_evidence", return_value={"path": str(shot)}):
                    diagnostic.capture_once(["fake.exe"], root, 10, report, expected=shot,
                                            progress=lambda event, _: events.append(event))
                self.assertEqual(report["status"], "CAPTURE_VERIFIED")
                self.assertIn("image_verified", events)
                if transfer:
                    self.assertEqual(report["dcc_usb_transfer_seconds"], .9)
                    self.assertLess(events.index("safe_to_move"), events.index("verification_started"))
                else:
                    self.assertNotIn("safe_to_move", events)

    def test_preflight_launches_dcc_and_captures_sequential_paths_on_selected_volume(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            selected = root / "External Photos"
            selected.mkdir()
            gui = root / "CameraControl.exe"
            gui.touch()
            exe = root / "CameraControlRemoteCmd.exe"
            camera = NikonCamera(root / "default", host_log="fixture.log")
            intent = SimpleNamespace(destination=str(selected), segments=2)
            shutter = {"last": "-"}

            def remote(_, command, records, **kwargs):
                return {"list cameras": "42", "get camera": "42", "get lastcaptured": shutter["last"],
                        "list camera": "camera.shutterspeed=30s\ncamera.compressionsetting=RAW",
                        "get transfer": "Save to PC only", "list property": "property.delay=0",
                        "list session": ("session.asksavepath=False\nsession.allowoverwrite=False\n"
                                         "session.useoriginalfilename=False")}[command]

            def capture(command, folder, timeout, report, *, expected, progress, **kwargs):
                self.assertEqual(str(expected.with_suffix("")), command[2].removeprefix("capturenoaf "))
                expected.touch()
                shutter["last"] = expected.name.lower()
                report.update(status="CAPTURE_VERIFIED", images=[{"path": str(expected)}], shutter_command_attempted=True)
                progress("image_verified", str(expected))

            inventory = {"devices": [{"Status": "OK", "InstanceId": r"USB\VID_04B0&PID_0443\00042"}], "clients": []}
            events = []
            canceled = threading.Event()
            with mock.patch.object(diagnostic, "find_executable", return_value=exe), \
                    mock.patch.object(diagnostic, "inventory", return_value=inventory), \
                    mock.patch.object(diagnostic, "remote", side_effect=remote), \
                    mock.patch.object(diagnostic, "capture_once", side_effect=capture) as commands, \
                    mock.patch.object(diagnostic.subprocess, "Popen") as launch:
                result = camera.prepare(intent, canceled, lambda *args: events.append(args))
                self.assertFalse(result.error)
                self.assertEqual(result.session.folder.parent, selected)
                self.assertEqual(launch.call_args.args[0], [str(gui)])
                self.assertEqual(Path(launch.call_args.kwargs["env"]["TEMP"]).parent, selected)
                for index in range(1, 3):
                    shot = SimpleNamespace(segment=index)
                    capture_result = camera.capture_waypoint(shot, canceled, result.session, lambda *args: events.append(args))
                    self.assertFalse(capture_result.error)
                    self.assertEqual(Path(capture_result.images[0]).name, f"IMG_{index:04d}.NEF")
                    self.assertEqual(Path(capture_result.images[0]).parent, result.session.folder)
                    self.assertTrue(Path(capture_result.report_path).is_file())
                shot_report = Path(capture_result.report_path).read_bytes()
                duplicate = camera.capture_waypoint(SimpleNamespace(segment=2), canceled, result.session,
                                                    lambda *args: events.append(args))
                self.assertIn("already exists", duplicate.error)
                self.assertEqual(commands.call_count, 2)
                self.assertEqual(Path(capture_result.report_path).read_bytes(), shot_report)
            self.assertEqual([e[0] for e in events].count("safe_to_move"), 2)
            self.assertEqual(json.loads(Path(result.report_path).read_text())["host_log"], "fixture.log")


if __name__ == "__main__":
    unittest.main()
