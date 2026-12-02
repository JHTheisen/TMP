"""Reusable, single-flight Nikon shutter service; no serial, motor or UI access.

Uses the tested DCC remote command and image verification from nikon_z6_test.
Cancellation prevents an unissued shutter request. Once issued, the camera may
finish its exposure/transfer; cancellation never retries it or moves the gimbal.
"""
from dataclasses import dataclass
from datetime import datetime
import json
import os
from pathlib import Path
import queue
import re
import shutil
import subprocess
import tempfile
import threading
import time
import uuid

import nikon_z6_test as diagnostic
from stepped_playback import PHOTO_PREFLIGHT_TIMEOUT


@dataclass(frozen=True)
class CaptureResult:
    request: object
    report_path: str = ""
    images: tuple = ()
    error: str = ""
    session: object = None


@dataclass(frozen=True)
class CameraProgress:
    request: object
    event: str
    detail: str
    at: float
    timestamp: str


class CameraEnumerationError(RuntimeError):
    pass


@dataclass(frozen=True)
class PhotoSession:
    folder: Path
    executable: Path
    serial: str
    host_log: str
    initial_image: str = "-"

    def image_path(self, segment):
        stem = f"IMG_{segment:04d}"
        if segment == 1 and (stem + ".NEF").casefold() == self.initial_image.casefold():
            # DCC 2.1.7 returns only a basename and can retain the previous
            # lastcaptured value during capture. Make this acknowledgment unique.
            stem += "_" + self.folder.name.rsplit("_", 1)[-1]
        return self.folder / (stem + ".NEF")

    def check_destination(self):
        if not self.folder.is_dir():
            raise OSError(f"Photo destination disconnected or unavailable: {self.folder}")
        if shutil.disk_usage(self.folder).free <= 0:
            raise OSError(f"Photo destination is full: {self.folder}")


def writable_destination(path):
    """Use a real write probe, including on removable and network volumes."""
    if not path.is_dir():
        raise FileNotFoundError(f"Photo destination unavailable: {path}")
    free = shutil.disk_usage(path).free
    if free <= 0:
        raise OSError(f"Photo destination is full: {path}")
    try:
        with tempfile.TemporaryFile(dir=path) as probe:
            probe.write(b"M09 photo destination\n")
            probe.flush()
    except OSError as error:
        raise OSError(f"Photo destination is not writable: {path} ({error})") from error
    return free


class NikonCamera:
    """Blocking digiCamControl adapter, serialized by CameraWorker."""
    def __init__(self, output, *, executable=None, timeout=120.0, host_log=""):
        self.output = Path(output)
        self.executable = executable
        self.timeout = timeout
        self.host_log = str(host_log or "")
        self.unresolved_image = None

    def _remaining(self, canceled, timeout=None):
        deadline = time.monotonic() + (self.timeout if timeout is None else timeout)

        def remaining():
            if canceled.is_set():
                raise RuntimeError("Camera request canceled")
            seconds = deadline - time.monotonic()
            if seconds <= 0:
                raise TimeoutError("Camera operation timed out")
            return seconds
        return remaining

    def _find_executable(self):
        exe = diagnostic.find_executable("remote", self.executable)
        if exe is None:
            raise RuntimeError("CameraControlRemoteCmd.exe not found; install digiCamControl")
        return exe

    @staticmethod
    def _usb_serial(inventory):
        devices = [device for device in inventory["devices"]
                   if re.match(r"USB\\VID_04B0&PID_0443\\", device["InstanceId"], re.I)]
        if len(devices) != 1 or devices[0]["Status"] != "OK":
            raise RuntimeError("Connect and power on exactly one healthy original Nikon Z6 (USB 04B0:0443)")
        serial = NikonCamera._serial(devices[0]["InstanceId"].rsplit("\\", 1)[-1])
        if not serial:
            raise RuntimeError("Windows did not report a usable serial for the USB Nikon Z6")
        return serial

    @staticmethod
    def _serial(value):
        value = value.strip()
        return value.lstrip("0") if re.fullmatch(r"[0-9]+", value) else ""

    @classmethod
    def _selected_z6(cls, remote, serial, *, select=False):
        listed = remote("list cameras").splitlines()
        matches = [value for value in listed if cls._serial(value) == serial]
        if len(matches) != 1:
            raise CameraEnumerationError(f"Expected one digiCamControl entry matching USB Nikon Z6 {serial}; "
                                         f"found {len(matches)}. Check the Z6 connection or remove duplicate entries")
        selected = remote("get camera")
        if select and cls._serial(selected) != serial:
            remote(f"set camera {matches[0]}")
            selected = remote("get camera")
        if cls._serial(selected) != serial:
            raise RuntimeError(f"Select Nikon Z6 {serial} in digiCamControl (current selection {selected!r})")

    @staticmethod
    def _settings(response):
        return {key.strip().casefold(): value.strip() for key, value in
                (line.split("=", 1) for line in response.splitlines() if "=" in line)}

    @classmethod
    def _camera_settings(cls, remote, report, *, nef=False):
        report["settings_before"] = remote("list camera")
        settings = cls._settings(report["settings_before"])
        shutter = settings.get("camera.shutterspeed", "").strip().lower()
        if not shutter or shutter in ("bulb", "time", "--"):
            raise RuntimeError("Stepped photos require a timed shutter speed; Bulb/Time is not supported")
        if nef and settings.get("camera.compressionsetting", "").strip().upper() != "RAW":
            raise RuntimeError("Set Nikon image quality to RAW (NEF only) for single-file stepped capture")
        if nef and settings.get("camera.burst_number", "1").strip() != "1":
            raise RuntimeError("Set the Nikon burst count to one exposure")
        if nef and settings.get("camera.hdrmode", "OFF").strip().upper() != "OFF":
            raise RuntimeError("Turn off Nikon HDR for stepped RAW capture")
        return settings

    @staticmethod
    def _ready(remote, expected=None):
        last = remote("get lastcaptured").strip()
        if not last:
            raise RuntimeError("digiCamControl did not return capture status")
        if expected is not None and last.casefold() != expected.casefold():
            raise RuntimeError(f"digiCamControl has not confirmed completion of {expected} (last captured: {last})")
        return last

    @classmethod
    def _wait_for_saved_image(cls, remote, canceled, expected, previous):
        while True:
            try:
                last = cls._ready(remote)
            except TimeoutError as failure:
                raise TimeoutError(f"Timed out confirming {expected} with digiCamControl: {failure}") from failure
            if last.casefold() == expected.casefold():
                return
            if last.casefold() not in ("-", previous.casefold()):
                raise RuntimeError(f"digiCamControl reported an unexpected capture: {last}")
            if canceled.wait(.25):
                raise RuntimeError("Camera request canceled while waiting for digiCamControl")

    @classmethod
    def _check_route(cls, remote):
        if remote("get transfer").strip().casefold() != "save to pc only":
            raise RuntimeError("Select Save to PC only in digiCamControl for single-file NEF transfer")
        # DCC 2.1.7 supports list session. Confirm that it describes the
        # selected camera's save options when a session was assigned to it.
        session = cls._settings(remote("list session"))
        if not {"session.asksavepath", "session.allowoverwrite", "session.useoriginalfilename"} <= session.keys():
            raise RuntimeError("Could not verify digiCamControl session save options")
        for prop in ("asksavepath", "allowoverwrite", "useoriginalfilename", "downloadthumbonly", "backup"):
            if session.get("session." + prop, "false").lower() != "false":
                raise RuntimeError(f"Turn off digiCamControl session option {prop} for stepped photos")
        properties = cls._settings(remote("list property"))
        for prop in ("nodownload", "useexternalshutter"):
            if properties.get("property." + prop, "false").lower() != "false":
                raise RuntimeError(f"Turn off digiCamControl camera option {prop} for stepped photos")
        if properties.get("property.photosessionname") and properties["property.photosessionname"] != session.get("session.name"):
            raise RuntimeError("Select the Nikon's assigned session in digiCamControl before starting")
        return properties

    @staticmethod
    def _remote(exe, report, remaining, limit=5):
        def call(command):
            try:
                return diagnostic.remote(exe, command, report["commands"], timeout=min(limit, remaining()))
            except subprocess.TimeoutExpired as error:
                raise TimeoutError(f"digiCamControl timed out on '{command}'. Check Settings > Remote control > Use named pipe") from error
        return call

    def prepare(self, request, canceled, progress):
        remaining = self._remaining(canceled, min(PHOTO_PREFLIGHT_TIMEOUT, self.timeout))
        folder = None
        report = {"status": "PREFLIGHT", "commands": [], "request": repr(request), "host_log": self.host_log}
        error = ""
        session = None
        try:
            remaining()
            output = Path(request.destination).expanduser().resolve() if request.destination else self.output.resolve()
            if output == self.output.resolve():
                output.mkdir(parents=True, exist_ok=True)
            free = writable_destination(output)
            progress("destination_ready", f"{output} ({free / 1024**3:.1f} GiB free)")
            exe = self._find_executable()
            progress("checking_camera", "Checking Windows USB inventory for the Nikon Z6")
            try:
                inventory = diagnostic.inventory(timeout=min(10, remaining()))
            except subprocess.TimeoutExpired as failure:
                raise TimeoutError("Windows USB inventory timed out. Check the Nikon USB connection") from failure
            report["inventory"] = inventory
            serial = self._usb_serial(inventory)
            launched = "cameracontrol" not in (name.casefold() for name in inventory.get("clients", ()))
            if launched:
                gui = exe.with_name("CameraControl.exe")
                if not gui.is_file():
                    raise RuntimeError(f"digiCamControl application not found: {gui}")
                staging = output / ".digicamcontrol-temp"
                staging.mkdir(exist_ok=True)
                writable_destination(staging)
                remaining()
                progress("starting_dcc", "Starting digiCamControl and waiting for its remote interface")
                subprocess.Popen([str(gui)], cwd=str(gui.parent),
                                 env={**os.environ, "TEMP": str(staging), "TMP": str(staging)})
                report["dcc_temp_on_launch"] = str(staging)
            progress("checking_camera", "Checking digiCamControl remote interface and Nikon Z6")
            startup_end = time.monotonic() + min(20, remaining())
            remote = self._remote(exe, report, remaining, limit=3)
            while True:
                try:
                    self._selected_z6(remote, serial, select=True)
                    self._camera_settings(remote, report, nef=True)
                    break
                except (RuntimeError, OSError) as failure:
                    # A newly launched GUI can expose the pipe before its
                    # Nikon driver and property lists are initialized.
                    transient = (isinstance(failure, (TimeoutError, CameraEnumerationError)) or
                                 "null reference" in str(failure).lower())
                    if not launched or not transient:
                        raise
                    retry_in = min(.3, startup_end - time.monotonic())
                    if retry_in <= 0:
                        raise TimeoutError(f"digiCamControl did not become ready: {failure}") from failure
                    if canceled.wait(retry_in):
                        remaining()
            remote = self._remote(exe, report, remaining)
            report["dcc_properties"] = self._check_route(remote)
            if self.unresolved_image is not None and not self.unresolved_image.is_file():
                raise RuntimeError(f"Previous shutter request is unresolved: {self.unresolved_image}. Inspect digiCamControl before restarting the dashboard.")
            last = self._ready(remote, self.unresolved_image.name if self.unresolved_image is not None else None)
            if last == "-" and not launched:
                raise RuntimeError("digiCamControl reports '-' for the last capture. Wait for any pending capture, or close digiCamControl so the dashboard can start an idle instance.")
            self.unresolved_image = None
            report["last_captured_before_session"] = last
            remaining()
            folder = output / (datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:12])
            folder.mkdir()
            writable_destination(folder)
            session = PhotoSession(folder, exe, serial, self.host_log, last)
            report["status"] = "PREFLIGHT_READY"
            with (folder / "session.json").open("x", encoding="utf-8") as stream:
                json.dump(report, stream, indent=2)
        except Exception as failure:
            error = f"{type(failure).__name__}: {failure}"
            # Failed runs may have no writable session folder. Surface the
            # last probe in the host log before returning the error.
            if report["commands"]:
                probe = report["commands"][-1]
                progress("preflight_probe_failed", f"{probe['command'][2]}: {error}")
                enumeration = next((entry for entry in reversed(report["commands"])
                                    if entry["command"][2] == "list cameras"), {})
                if enumeration.get("stdout"):
                    progress("preflight_camera_list", repr(enumeration["stdout"][:500]))
            session = None
        return CaptureResult(request, str(folder / "session.json") if folder else "", error=error, session=session)

    def capture_waypoint(self, request, canceled, session, progress):
        remaining = self._remaining(canceled)
        expected = session.image_path(request.segment)
        folder = session.folder / f"IMG_{request.segment:04d}_diagnostics"
        report_path = folder / "report.json"
        report = {"status": "PREFLIGHT", "commands": [], "request": repr(request), "images": [], "events": [],
                  "host_log": session.host_log, "expected_image": str(expected),
                  "exposure_started_at": None, "exposure_completed_at": None, "sensor_readout_completed_at": None}
        error, images = "", ()
        created = False
        request_started = time.monotonic()

        def record(event, detail):
            report["events"].append({"event": event, "detail": detail, "at": datetime.now().astimezone().isoformat()})
            progress(event, detail)

        try:
            remaining()
            writable_destination(session.folder)
            if any(path.name.casefold() == expected.name.casefold() for path in session.folder.iterdir()):
                raise FileExistsError(f"Photo already exists: {expected}")
            folder.mkdir()
            created = True
            remote = self._remote(session.executable, report, remaining)
            record("checking_camera", "Checking Nikon Z6 before shutter release")
            self._selected_z6(remote, session.serial)
            settings = self._camera_settings(remote, report, nef=True)
            properties = self._check_route(remote)
            previous = session.initial_image if request.segment == 1 else session.image_path(request.segment - 1).name
            self._ready(remote, previous)
            delay = settings.get("camera.exposure_delay_mode", "unknown")
            record("shutter_delay", f"Nikon {delay} / DCC {properties.get('property.delay', '?')} s")
            report["configured_exposure"] = settings["camera.shutterspeed"]
            record("exposure_setting", report["configured_exposure"])
            command = [str(session.executable), "/c", "capturenoaf " + str(expected.with_suffix("")), "/clean"]
            report["checks_seconds"] = time.monotonic() - request_started
            diagnostic.capture_once(command, folder, remaining(), report, canceled=canceled, expected=expected,
                                    progress=record, check_destination=session.check_destination)
            if report["status"] != "CAPTURE_VERIFIED":
                if report.get("remote_command_error") or report.get("utility_terminated_at_timeout"):
                    problem = report.get("remote_command_error") or "remote shutter command timed out"
                    raise RuntimeError(f"Shutter command unconfirmed: {problem}. Inspect the Nikon and digiCamControl before retrying")
                bad_file = next(iter(report.get("file_verification_errors", {}).values()), "")
                if bad_file:
                    raise RuntimeError(f"Could not verify {expected}: {bad_file}")
                if report.get("camera_object_observed") or report.get("first_image_seen_ms") is not None:
                    raise TimeoutError(f"NEF download or verification timed out for {expected}. Check the save destination and digiCamControl transfer")
                raise TimeoutError(f"Timed out waiting for exposure or image evidence at {expected}. Check the Nikon and digiCamControl before retrying")
            # A stored NEF proves motion-sensitive readout is over even with no DCC log.
            if not any(event["event"] == "safe_to_move" for event in report["events"]):
                record("safe_to_move", "Conservative fallback: expected Nikon NEF verified")
            record("waiting_for_camera", "Waiting for digiCamControl to confirm the saved NEF")
            self._wait_for_saved_image(remote, canceled, expected.name, previous)
            session.check_destination()
            images = tuple(item["path"] for item in report["images"])
            record("camera_ready", "digiCamControl confirmed the current NEF and can accept the next request")
        except Exception as failure:
            error = f"{type(failure).__name__}: {failure}"
            if report.get("shutter_command_attempted"):
                # DCC can use a lower-case NEF extension.
                self.unresolved_image = expected
        if report.get("shutter_command_attempted"):
            first = report.get("first_image_seen_ms")
            evidence = report["images"][0] if report["images"] else {}
            verified = evidence.get("verified_after_ms")
            exif_exposure = evidence.get("exif", {}).get("exposure_seconds")

            def seconds(value):
                return "unknown" if value is None else f"{value:.3f}s"

            command_ms = report.get("command_return_ms")
            record("capture_timing", f"checks={seconds(report.get('checks_seconds'))} "
                   f"command={seconds(None if command_ms is None else command_ms / 1000)} "
                   f"exposure_setting={report['configured_exposure']} exif_exposure={seconds(exif_exposure)} "
                   f"usb_download={seconds(report.get('dcc_usb_transfer_seconds'))} "
                   f"file_verification={seconds((verified - first) / 1000 if first is not None and verified is not None else None)} "
                   f"camera_total={seconds(time.monotonic() - request_started)}")
        report.update(error=error, cancellation_requested=canceled.is_set())
        try:
            if created:
                with report_path.open("x", encoding="utf-8") as stream:
                    json.dump(report, stream, indent=2)
        except OSError as failure:
            error = error or f"Photo destination/report unavailable: {failure}"
        return CaptureResult(request, str(report_path) if created else "", images, error)

    def capture(self, request, canceled):
        folder = self.output.resolve() / (datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex)
        folder.mkdir(parents=True, exist_ok=False)
        report_path = folder / "report.json"
        report = {"backend": "remote", "request": repr(request), "commands": [],
                  "shutter_command_attempted": False, "status": "PREFLIGHT"}
        remaining = self._remaining(canceled)

        try:
            remaining()
            exe = self._find_executable()
            report["inventory"] = diagnostic.inventory(timeout=remaining())
            serial = self._usb_serial(report["inventory"])

            def remote(command):
                return diagnostic.remote(exe, command, report["commands"], timeout=remaining())

            self._selected_z6(remote, serial)
            self._camera_settings(remote, report)
            command = [str(exe), "/c", "capturenoaf " + str(folder / "capture"), "/clean"]
            diagnostic.capture_once(command, folder, remaining(), report, canceled=canceled)
            if report["status"] != "CAPTURE_VERIFIED":
                raise RuntimeError("Capture not confirmed; inspect camera/report before retrying: " + report["status"])
            images = tuple(item["path"] for item in report["images"])
            return CaptureResult(request, str(report_path), images)
        except Exception as error:
            report["error"] = f"{type(error).__name__}: {error}"
            return CaptureResult(request, str(report_path), error=report["error"])
        finally:
            report["cancellation_requested"] = canceled.is_set()
            report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")


class CameraWorker:
    """Nonblocking submit/poll/cancel API, also usable by future sky photography.

    One outstanding job, including canceled jobs still draining. There is no
    shutter queue and no retry. Request identity prevents late results from
    completing a later sequence. No camera I/O runs under the service lock.
    """
    def __init__(self, camera):
        self.camera = camera
        self._lock = threading.Lock()
        self._results = queue.Queue(maxsize=1)
        self._progress = queue.SimpleQueue()
        self._active = None
        self._closed = False
        self._watch = None
        self._watch_failure = None

    def submit(self, request, *, preparation=False, session=None):
        with self._lock:
            if self._closed or self._active is not None or not self._results.empty():
                return False
            canceled = threading.Event()
            self._active = (request, canceled)
            thread = threading.Thread(target=self._run, args=(request, canceled, preparation, session),
                                      name="nikon-camera", daemon=True)
            try:
                thread.start()
            except Exception:
                self._active = None
                raise
            return True

    def _run(self, request, canceled, preparation, session):
        def progress(event, detail):
            self._progress.put(CameraProgress(request, event, detail, time.monotonic(),
                                              datetime.now().astimezone().isoformat(timespec="milliseconds")))
        try:
            if canceled.is_set():
                result = CaptureResult(request, error="Canceled before camera work")
            elif preparation:
                result = self.camera.prepare(request, canceled, progress)
            elif session is not None:
                result = self.camera.capture_waypoint(request, canceled, session, progress)
            else:
                result = self.camera.capture(request, canceled)
        except Exception as error:
            result = CaptureResult(request, error=f"{type(error).__name__}: {error}")
        with self._lock:
            self._results.put_nowait(result)
            self._active = None

    def poll(self):
        try:
            return self._results.get_nowait()
        except queue.Empty:
            return None

    def poll_progress(self):
        events = []
        while True:
            try:
                events.append(self._progress.get_nowait())
            except queue.Empty:
                return events

    def watch_destination(self, session):
        if self._watch is not None:
            self._watch.set()
        self._watch_failure = None
        self._watch = None
        if session is not None:
            stop = threading.Event()
            self._watch = stop
            thread = threading.Thread(target=self._watch_destination, args=(session, stop),
                                      name="nikon-destination", daemon=True)
            thread.start()

    def _watch_destination(self, session, stop):
        while not stop.is_set():
            try:
                writable_destination(session.folder)
            except OSError as failure:
                self._watch_failure = (stop, f"Photo destination became unavailable: {failure}")
                return
            stop.wait(.5)

    def destination_error(self):
        failure = self._watch_failure
        return failure[1] if failure is not None and failure[0] is self._watch else ""

    def cancel(self, request):
        with self._lock:
            if self._active is not None and self._active[0] is request:
                self._active[1].set()

    def close(self):
        # Never wait on USB/software while STOP, serial cleanup or UI exit waits.
        with self._lock:
            self._closed = True
            if self._active is not None:
                self._active[1].set()
            self.watch_destination(None)
