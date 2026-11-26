"""Reusable, single-flight Nikon shutter service; no serial, motor or UI access.

Uses the tested DCC remote command and image verification from nikon_z6_test.
Cancellation prevents an unissued shutter request. Once issued, the camera may
finish its exposure/transfer; cancellation never retries it or moves the gimbal.
"""
from dataclasses import dataclass
from datetime import datetime
import json
from pathlib import Path
import queue
import re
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


class NikonCamera:
    """Blocking camera adapter, called only by CameraWorker.

    DCC must already own the USB camera. No exposure/focus setters, automatic
    software launch, retries, or assumptions about the camera's release delay.
    Timeout covers preflight and capture/transfer, not a predicted exposure.
    """
    def __init__(self, output, *, executable=None, timeout=120.0):
        self.output = Path(output)
        self.executable = executable
        self.timeout = timeout

    def capture(self, request, canceled):
        folder = self.output.resolve() / (datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex)
        folder.mkdir(parents=True, exist_ok=False)
        report_path = folder / "report.json"
        report = {"backend": "remote", "request": repr(request), "commands": [],
                  "shutter_command_attempted": False, "status": "PREFLIGHT"}
        deadline = time.monotonic() + self.timeout

        def remaining():
            if canceled.is_set():
                raise RuntimeError("Camera request canceled; no further camera commands")
            seconds = deadline - time.monotonic()
            if seconds <= 0:
                raise TimeoutError("Camera operation timed out")
            return seconds

        try:
            remaining()
            exe = diagnostic.find_executable("remote", self.executable)
            if exe is None:
                raise RuntimeError("CameraControlRemoteCmd.exe not found; install/configure digiCamControl")
            report["inventory"] = diagnostic.inventory(timeout=remaining())
            devices = report["inventory"]["devices"]
            if (len(devices) != 1 or devices[0]["Status"] != "OK" or
                    not re.match(r"USB\\VID_04B0&PID_0443\\", devices[0]["InstanceId"], re.I)):
                raise RuntimeError("Require exactly one healthy original Nikon Z6 (USB 04B0:0443)")

            def remote(command):
                return diagnostic.remote(exe, command, report["commands"], timeout=remaining())

            serials = remote("list cameras").splitlines()
            selected = remote("get camera")
            serial = devices[0]["InstanceId"].rsplit("\\", 1)[-1].lstrip("0")
            if len(serials) != 1 or serials[0] != selected or selected.lstrip("0") != serial:
                raise RuntimeError("DCC selection does not uniquely match the USB Z6")
            report["settings_before"] = remote("list camera")
            settings = dict(line.split("=", 1) for line in report["settings_before"].splitlines() if "=" in line)
            shutter = settings.get("camera.shutterspeed", "").strip().lower()
            if not shutter or shutter in ("bulb", "time", "--"):
                raise RuntimeError("Stepped photos require a timed shutter speed; Bulb/Time is not supported")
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
        self._active = None
        self._closed = False

    def submit(self, request):
        with self._lock:
            if self._closed or self._active is not None or not self._results.empty():
                return False
            canceled = threading.Event()
            self._active = (request, canceled)
            thread = threading.Thread(target=self._run, args=(request, canceled),
                                      name="nikon-camera", daemon=True)
            try:
                thread.start()
            except Exception:
                self._active = None
                raise
            return True

    def _run(self, request, canceled):
        try:
            if canceled.is_set():
                result = CaptureResult(request, error="Canceled before camera work")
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
