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


@dataclass(frozen=True)
class PhotoSession:
    folder: Path
    executable: Path
    serial: str
    host_log: str
    initial_image: str = "-"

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

    def _remaining(self, canceled):
        deadline = time.monotonic() + self.timeout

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
        devices = inventory["devices"]
        if (len(devices) != 1 or devices[0]["Status"] != "OK" or
                not re.match(r"USB\\VID_04B0&PID_0443\\", devices[0]["InstanceId"], re.I)):
            raise RuntimeError("Connect and power on exactly one healthy original Nikon Z6 (USB 04B0:0443)")
        return devices[0]["InstanceId"].rsplit("\\", 1)[-1].lstrip("0")

    @staticmethod
    def _settings(response):
        return dict(line.split("=", 1) for line in response.splitlines() if "=" in line)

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
            last = cls._ready(remote)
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
            return diagnostic.remote(exe, command, report["commands"], timeout=min(limit, remaining()))
        return call

    def prepare(self, request, canceled, progress):
        remaining = self._remaining(canceled)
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
            inventory = diagnostic.inventory(timeout=remaining())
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
            remote = self._remote(exe, report, remaining, limit=2)
            progress("checking_camera", "Checking digiCamControl remote interface and Nikon Z6")
            startup_end = time.monotonic() + min(20, remaining())
            while True:
                try:
                    cameras = remote("list cameras").splitlines()
                    selected = remote("get camera")
                    if len(cameras) == 1 and cameras[0] == selected and selected.lstrip("0") == serial:
                        break
                    problem = "digiCamControl does not select the connected Nikon Z6 exclusively"
                except (OSError, RuntimeError, subprocess.TimeoutExpired) as failure:
                    problem = f"Remote interface unavailable: {failure}"
                if time.monotonic() >= startup_end:
                    raise RuntimeError(problem + ". Check digiCamControl's remote/pipe server and camera connection.")
                if canceled.wait(.3):
                    remaining()
            remote = self._remote(exe, report, remaining)
            self._camera_settings(remote, report, nef=True)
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
            session = PhotoSession(folder, exe, selected, self.host_log, last)
            report["status"] = "PREFLIGHT_READY"
            with (folder / "session.json").open("x", encoding="utf-8") as stream:
                json.dump(report, stream, indent=2)
        except Exception as failure:
            error = f"{type(failure).__name__}: {failure}"
            session = None
        return CaptureResult(request, str(folder / "session.json") if folder else "", error=error, session=session)

    def capture_waypoint(self, request, canceled, session, progress):
        remaining = self._remaining(canceled)
        expected = session.folder / f"IMG_{request.segment:04d}.NEF"
        folder = session.folder / f"IMG_{request.segment:04d}_diagnostics"
        report_path = folder / "report.json"
        report = {"status": "PREFLIGHT", "commands": [], "request": repr(request), "images": [], "events": [],
                  "host_log": session.host_log, "expected_image": str(expected),
                  "exposure_started_at": None, "exposure_completed_at": None, "sensor_readout_completed_at": None}
        error, images = "", ()
        created = False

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
            if remote("get camera") != session.serial or remote("list cameras").splitlines() != [session.serial]:
                raise RuntimeError("digiCamControl lost the selected Nikon Z6")
            settings = self._camera_settings(remote, report, nef=True)
            properties = self._check_route(remote)
            previous = session.initial_image if request.segment == 1 else f"IMG_{request.segment - 1:04d}.NEF"
            self._ready(remote, previous)
            delay = settings.get("camera.exposure_delay_mode", "unknown")
            record("shutter_delay", f"Nikon {delay} / DCC {properties.get('property.delay', '?')} s")
            record("exposure_setting", settings["camera.shutterspeed"])
            command = [str(session.executable), "/c", "capturenoaf " + str(expected.with_suffix("")), "/clean"]
            diagnostic.capture_once(command, folder, remaining(), report, canceled=canceled, expected=expected,
                                    progress=record, check_destination=session.check_destination)
            if report["status"] != "CAPTURE_VERIFIED":
                raise RuntimeError("NEF capture unconfirmed: " + (report.get("remote_command_error") or report["status"]))
            # A stored NEF proves motion-sensitive readout is over even with no DCC log.
            if not any(event["event"] == "safe_to_move" for event in report["events"]):
                record("safe_to_move", "Conservative fallback: expected Nikon NEF verified")
            record("checking_camera", "Waiting for digiCamControl to confirm the saved NEF")
            self._wait_for_saved_image(remote, canceled, expected.name, previous)
            session.check_destination()
            images = tuple(item["path"] for item in report["images"])
            record("camera_ready", "digiCamControl confirmed the current NEF and can accept the next request")
        except Exception as failure:
            error = f"{type(failure).__name__}: {failure}"
            if report.get("shutter_command_attempted"):
                # DCC can use a lower-case NEF extension.
                self.unresolved_image = expected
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

            serials = remote("list cameras").splitlines()
            selected = remote("get camera")
            if len(serials) != 1 or serials[0] != selected or selected.lstrip("0") != serial:
                raise RuntimeError("DCC selection does not uniquely match the USB Z6")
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
