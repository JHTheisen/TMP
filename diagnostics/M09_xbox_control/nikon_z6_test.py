"""Standalone Nikon Z6 / digiCamControl diagnostic (Python standard library only).

Inspect: python nikon_z6_test.py
One exposure: python nikon_z6_test.py --capture
With an existing DCC GUI/Live View session:
    python nikon_z6_test.py --backend remote --capture

Install digiCamControl separately, with the operator's approval. No installers,
drivers, serial ports, exposure setters, autofocus commands, or retries here.
The standalone backend requires the DCC GUI to be closed; remote requires it
running with its pipe server enabled. Close other USB camera clients first.
Do not press the camera shutter or run another capture job during this test.
The output directory is unique per run. DCC controls the actual JPEG/NEF format;
we do not change it. Remote capture changes DCC's session folder/name template.

Success requires a newly transferred image with original-Z6 EXIF metadata and
a capture timestamp near the command, or a matching new camera-object/transfer
event in DCC's local log if the camera clock differs from the computer.
This is evidence of capture, not a full JPEG/RAW decode or physical shutter timer.
Command return and file verification timings include software/transfer overhead.
An unverified/timeout result must be investigated before another exposure.

Docs: https://digicamcontrol.com/learn/userguide/cmd
      https://digicamcontrol.com/learn/userguide/remoteutil
      https://digicamcontrol.com/learn/userguide/singlecmd
"""

import argparse
import csv
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
import time
import uuid

DEFAULT_DCC_LOG = Path(os.environ.get("ProgramData", r"C:\ProgramData")) / "digiCamControl/Log/app.log"
DCC_ERROR = re.compile(r"^\s*(?:unusual error|error|exception|unknow[n]?|timeout)\b", re.I | re.M)


def transfer_evidence(started_wall, ended_wall):
    """Corroborate one new camera object and completed transfer in this run's window."""
    try:
        text = DEFAULT_DCC_LOG.read_text(encoding="utf-8-sig", errors="replace")
    except OSError:
        return None
    lines = []
    for line in text.splitlines():
        try:
            stamp = datetime.strptime(line[:23], "%Y-%m-%d %H:%M:%S,%f").timestamp()
        except ValueError:
            continue
        if started_wall <= stamp <= ended_wall:
            lines.append(line)
    events = [i for i, line in enumerate(lines) if "CONST_Event_ObjectAddedInSdramC101" in line]
    completed = [i for i, line in enumerate(lines) if "Photo transfer done." in line]
    if len(events) != 1 or len(completed) != 1 or events[0] >= completed[0]:
        return None
    return {"source": str(DEFAULT_DCC_LOG), "lines": lines[events[0]:completed[0] + 1]}


def run(command, timeout=30):
    start = time.perf_counter()
    result = subprocess.run(command, capture_output=True, text=True,
                            errors="replace", timeout=timeout,
                            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    return {"command": command, "returncode": result.returncode,
            "stdout": result.stdout, "stderr": result.stderr,
            "elapsed_ms": round((time.perf_counter() - start) * 1000, 3)}


def inventory(timeout=30):
    ps = r"""
    $ErrorActionPreference='Stop'
    $devices=@(Get-PnpDevice -PresentOnly | Where-Object {
        $_.InstanceId -match '^USB\\VID_04B0' } |
        Select-Object Status,Class,FriendlyName,InstanceId)
    $clients=@(Get-Process | Where-Object {
        $_.ProcessName -match '^(CameraControl.*|obs.*|NK.*|Nikon.*|NX.*)$' } |
        Select-Object -ExpandProperty ProcessName)
    @{devices=$devices; clients=$clients} | ConvertTo-Json -Depth 4 -Compress
    """
    result = run(["powershell.exe", "-NoProfile", "-NonInteractive", "-Command", ps], timeout=timeout)
    if result["returncode"]:
        raise RuntimeError("Windows device inventory failed: " + result["stderr"])
    return json.loads(result["stdout"])


def find_executable(backend, explicit=None):
    name = "CameraControlRemoteCmd.exe" if backend == "remote" else "CameraControlCmd.exe"
    if explicit:
        candidates = [Path(explicit)]
    else:
        candidates = [Path(root) / "digiCamControl" / name for root in
                      (os.environ.get("ProgramFiles", r"C:\Program Files"),
                       os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)"))]
        found = shutil.which(name)
        if found:
            candidates.insert(0, Path(found))
    return next((p.resolve() for p in candidates if p.is_file()), None)


def remote(exe, command, records, timeout=30):
    args = [str(exe), "/c", command, "/clean"]
    try:
        result = run(args, timeout)
    except subprocess.TimeoutExpired as error:
        records.append({"command": args, "timeout_seconds": error.timeout})
        raise
    records.append(result)
    response = "\n".join(line.strip() for line in result["stdout"].splitlines()
                         if line.strip() and not line.lower().startswith("digicamcontrol remote"))
    if result["returncode"] or DCC_ERROR.search(response) or result["stderr"].strip():
        raise RuntimeError(f"digiCamControl '{command}' failed: " + (response or result["stderr"].strip()
                           or f"exit code {result['returncode']}"))
    # DCC 2.1.7 /clean still JSON-quotes scalar strings (e.g. get camera).
    if response.startswith('"'):
        decoded = json.loads(response)
        if isinstance(decoded, str):
            return decoded
    return response


def tiff_metadata(data):
    """Read only bounded TIFF/EXIF IFDs, including NEF's TIFF container."""
    if data[:4] not in (b"II*\x00", b"MM\x00*"):
        raise ValueError("No TIFF/EXIF header")
    endian = "<" if data[:2] == b"II" else ">"

    def unpack(fmt, offset):
        return struct.unpack_from(endian + fmt, data, offset)

    names = {0x010F: "make", 0x0110: "model", 0x9003: "datetime_original",
             0x829A: "exposure_seconds", 0x829D: "f_number", 0x8827: "iso"}
    result, visited = {}, set()

    def read_ifd(offset):
        if not offset or offset in visited or len(visited) >= 8:
            return
        visited.add(offset)
        count, = unpack("H", offset)
        if count > 512:
            raise ValueError("Invalid IFD size")
        for index in range(count):
            pos = offset + 2 + index * 12
            tag, kind, length = unpack("HHI", pos)
            value, = unpack("I", pos + 8)
            if tag == 0x8769:
                read_ifd(value)
            if tag not in names:
                continue
            unit = {2: 1, 3: 2, 4: 4, 5: 8}.get(kind)
            if not unit or not 0 < length <= 256:
                continue
            size = unit * length
            start = pos + 8 if size <= 4 else value
            if start + size > len(data):
                raise ValueError("Truncated EXIF value")
            if kind == 2:
                parsed = data[start:start + size].rstrip(b"\x00").decode("ascii", "replace")
            elif kind == 5:
                numerator, denominator = unpack("II", start)
                parsed = numerator / denominator if denominator else None
            else:
                parsed = unpack("H" if kind == 3 else "I", start)[0]
            result[names[tag]] = parsed
    read_ifd(unpack("I", 4)[0])
    return result


def image_evidence(path, started_wall, ended_wall, transfer=None):
    data = path.read_bytes()
    if len(data) < 1024:
        raise ValueError("Image too small")
    if path.suffix.lower() == ".nef" and data[:4] not in (b"II*\x00", b"MM\x00*"):
        raise ValueError("NEF has no TIFF header")
    if data[:2] == b"\xff\xd8":
        if not data.endswith(b"\xff\xd9"):
            raise ValueError("Incomplete JPEG")
        pos, metadata = 2, None
        while pos + 4 <= len(data):
            if data[pos] != 255:
                break
            marker = data[pos + 1]
            if marker in (0xDA, 0xD9):
                break
            length = int.from_bytes(data[pos + 2:pos + 4], "big")
            if length < 2 or pos + 2 + length > len(data):
                raise ValueError("Invalid JPEG segment")
            segment = data[pos + 4:pos + 2 + length]
            if marker == 0xE1 and segment.startswith(b"Exif\x00\x00"):
                metadata = tiff_metadata(segment[6:])
                break
            pos += 2 + length
        if metadata is None:
            raise ValueError("No JPEG EXIF")
    else:
        metadata = tiff_metadata(data)
    model = re.sub(r"\s+", "", metadata.get("model", "")).upper()
    if model not in ("NIKONZ6", "Z6"):
        raise ValueError("EXIF model is not the original Nikon Z6: " + model)
    shot = datetime.strptime(metadata.get("datetime_original", ""), "%Y:%m:%d %H:%M:%S").timestamp()
    clock_matches = started_wall - 300 <= shot <= ended_wall + 300
    if not clock_matches and transfer is None:
        raise ValueError("EXIF capture time outside test window; check camera clock")
    return {"path": str(path), "bytes": len(data), "sha256": hashlib.sha256(data).hexdigest(),
            "exif": metadata, "camera_clock_matches": clock_matches,
            "camera_clock_offset_from_command_seconds": round(shot - started_wall, 3),
            "verification": "new stable file, image header, Z6 EXIF, " +
                            ("capture time" if clock_matches else "camera object and completed transfer log"),
            "transfer_evidence": transfer}


class DccCaptureLog:
    """Read only appended lines. DCC messages are diagnostics, without a shot ID."""
    markers = {
        "CONST_Event_ObjectAddedInSdramC101": "camera_object_available",
        "Photo transfer begin": "download_started",
        "Transfer time :": "download_completed",
        "Photo transfer done.": "dcc_save_completed",
    }

    def __init__(self, path):
        self.path = path
        self.offset = None
        self.pending = b""
        try:
            stat = path.stat()
            self.offset = stat.st_size
            self.identity = stat.st_ino, stat.st_dev
        except OSError:
            pass

    def read(self):
        if self.offset is None:
            return []
        try:
            with self.path.open("rb") as stream:
                stat = os.fstat(stream.fileno())
                if (stat.st_ino, stat.st_dev) != self.identity or stat.st_size < self.offset:
                    self.offset = None  # Rotation loses correlation with this command.
                    return []
                stream.seek(self.offset)
                new = stream.read(65536)
                self.offset = stream.tell()
        except OSError:
            return []
        lines = (self.pending + new).split(b"\n")
        self.pending = lines.pop()[-65536:]
        events = []
        for line in lines:
            line = line.decode("utf-8", "replace").rstrip()
            for marker, event in self.markers.items():
                if marker in line:
                    events.append((event, line))
                    break
        return events


def capture_once(command, folder, timeout, report, *, canceled=None, expected=None,
                 progress=None, check_destination=None):
    """Exactly one command; never retry after ambiguous success or timeout."""
    report["capture_command"] = command
    start, wall = time.perf_counter(), time.time()
    report["capture_started_local"] = datetime.fromtimestamp(wall).isoformat()
    report["shutter_command_attempted"] = False
    stable, errors, verified = {}, {}, {}
    return_seen = None
    dcc_log = DccCaptureLog(DEFAULT_DCC_LOG) if progress else None
    transfer_events = []
    transfer_lines = []
    expected_transfer = ["camera_object_available", "download_started", "download_completed"]
    safe_seen = verification_started = False
    next_destination_check = start
    with (folder / "stdout.txt").open("w", encoding="utf-8") as out, \
            (folder / "stderr.txt").open("w", encoding="utf-8") as err:
        if check_destination:
            check_destination()
        if canceled is not None and canceled.is_set():
            raise RuntimeError("Camera request canceled before shutter dispatch")
        proc = subprocess.Popen(command, stdout=out, stderr=err,
                                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        report["shutter_command_attempted"] = True
        try:
            if progress:
                progress("shutter_command_issued", "Remote process started")
            while time.perf_counter() - start < timeout:
                now = time.perf_counter()
                if check_destination and now >= next_destination_check:
                    check_destination()
                    next_destination_check = now + .5
                if dcc_log:
                    for event, line in dcc_log.read():
                        transfer_events.append(event)
                        transfer_lines.append(line)
                        progress(event, line)
                        if event == "download_completed":
                            duration = re.search(r"Transfer time :\s*(\d*[.,]?\d+)", line)
                            if duration:
                                report["dcc_usb_transfer_seconds"] = float(duration[1].replace(",", "."))
                if proc.poll() is not None and return_seen is None:
                    return_seen = now
                    report["command_return_ms"] = round((now - start) * 1000, 3)
                    report["command_returncode"] = proc.returncode
                    if progress:
                        progress("shutter_command_returned", f"Exit code {proc.returncode}")
                    if expected is not None:
                        output = "\n".join((folder / name).read_text(encoding="utf-8", errors="replace")
                                           for name in ("stdout.txt", "stderr.txt"))
                        if proc.returncode or DCC_ERROR.search(output):
                            report["remote_command_error"] = output.strip() or f"exit code {proc.returncode}"
                            break
                if expected is None:
                    paths = folder.rglob("*")
                else:
                    # The absolute, unique session filename is the correlation key.
                    # Case-insensitive matching also covers DCC's lower-case extension.
                    paths = (path for path in expected.parent.iterdir()
                             if path.name.casefold() == expected.name.casefold())
                for path in paths:
                    if path.suffix.lower() not in (".jpg", ".jpeg", ".nef", ".tif", ".tiff") or path in verified:
                        continue
                    try:
                        stat = path.stat()
                        signature = (stat.st_size, stat.st_mtime_ns)
                        if (progress and expected is not None and return_seen is not None and not safe_seen
                                and (canceled is None or not canceled.is_set())
                                and transfer_events in (expected_transfer, expected_transfer + ["dcc_save_completed"])):
                            with path.open("rb") as image:
                                if image.read(4) in (b"II*\x00", b"MM\x00*"):
                                    safe_seen = True
                                    progress("safe_to_move", "Nikon USB transfer completed and the expected NEF is being saved")
                        previous = stable.get(path)
                        if previous is None or previous[0] != signature:
                            if previous is None:
                                report.setdefault("first_image_seen_ms", round((now - start) * 1000, 3))
                                if progress:
                                    progress("destination_file_seen", str(path))
                            stable[path] = (signature, now)
                            continue
                        if now - previous[1] < 1.5:
                            continue
                        if progress and not verification_started:
                            verification_started = True
                            progress("verification_started", str(path))
                        ended_wall = time.time()
                        if dcc_log is None:
                            transfer = transfer_evidence(wall, ended_wall)
                        elif transfer_events == expected_transfer + ["dcc_save_completed"]:
                            transfer = {"source": str(dcc_log.path), "lines": transfer_lines.copy()}
                        else:
                            transfer = None
                        evidence = image_evidence(path, wall, ended_wall, transfer)
                        after = path.stat()
                        if (after.st_size, after.st_mtime_ns) != signature:
                            stable.pop(path, None)
                            continue
                        evidence["verified_after_ms"] = round((time.perf_counter() - start) * 1000, 3)
                        verified[path] = evidence
                        if progress:
                            progress("image_verified", str(path))
                    except (OSError, ValueError, struct.error) as exc:
                        errors[str(path)] = str(exc)
                if verified and return_seen is not None and (expected is not None or now - return_seen >= 2):
                    break
                time.sleep(0.1)
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait(timeout=2)
                report["utility_terminated_at_timeout"] = True
                # Killing the utility cannot retract a command already sent to the camera/GUI.
            report["images"] = list(verified.values())
            report["capture_finished_local"] = datetime.now().isoformat()
            report["file_verification_errors"] = {k: v for k, v in errors.items()
                                                   if Path(k) not in verified}
            report["camera_object_observed"] = "camera_object_available" in transfer_events
    report["physical_shutter_latency_ms"] = None
    report["timing_note"] = "Host timings include scheduling, exposure/processing/transfer; not shutter lag."
    report["status"] = "CAPTURE_VERIFIED" if verified else "CAPTURE_UNVERIFIED"
    if report.get("utility_terminated_at_timeout") or report.get("command_returncode", 0) or report.get("remote_command_error"):
        report["status"] += "_WITH_COMMAND_ERROR"


def verify_existing_run(folder):
    """Recheck the existing shot without launching a utility or taking another photo."""
    folder = folder.resolve()
    report = json.loads((folder / "report.json").read_text(encoding="utf-8"))
    if not report.get("shutter_command_attempted") or not report.get("first_image_seen_ms"):
        raise ValueError("Run contains no observed transferred image")
    started = datetime.fromisoformat(report["capture_started_local"]).timestamp()
    ended = started + max(report.get("command_return_ms", 0), report["first_image_seen_ms"]) / 1000 + 1
    transfer = transfer_evidence(started, ended)
    if transfer is None:
        raise ValueError("No unique camera-object/completed-transfer event for this run")
    candidates = set(report.get("file_verification_errors", {}))
    candidates.update(item["path"] for item in report.get("images", []))
    verified = []
    for candidate in candidates:
        path = Path(candidate).resolve()
        if not path.is_relative_to(folder):
            raise ValueError("Image is outside the selected diagnostic run")
        verified.append(image_evidence(path, started, ended, transfer))
    if not verified:
        raise ValueError("No original image candidates recorded")
    result = {"status": "CAPTURE_VERIFIED", "verification_only_no_new_capture": True,
              "original_report": str(folder / "report.json"), "images": verified,
              "command_return_ms": report.get("command_return_ms"),
              "first_image_seen_ms": report["first_image_seen_ms"],
              "settings_snapshot_identical": report.get("settings_snapshot_identical"),
              "physical_shutter_latency_ms": None}
    if report.get("command_returncode") or report.get("utility_terminated_at_timeout"):
        result["status"] += "_WITH_COMMAND_ERROR"
    (folder / "verification.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result, indent=2))
    return 0 if result["status"] == "CAPTURE_VERIFIED" else 3


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--capture", action="store_true", help="send exactly one no-AF capture command")
    parser.add_argument("--verify-run", type=Path, help="verify a previous run's files/logs without another capture")
    parser.add_argument("--backend", choices=("standalone", "remote"), default="standalone")
    parser.add_argument("--exe", help="explicit path to the selected DCC command utility")
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parent / "nikon_z6_diagnostics")
    parser.add_argument("--timeout", type=float, default=60, help="capture/transfer timeout in seconds")
    args = parser.parse_args()
    if args.verify_run:
        if args.capture:
            parser.error("--verify-run cannot be combined with --capture")
        try:
            return verify_existing_run(args.verify_run)
        except (OSError, ValueError, KeyError, struct.error) as exc:
            print("Verification failed:", exc, file=sys.stderr)
            return 3
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be finite and positive")
    folder = args.output.resolve() / (datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:8])
    folder.mkdir(parents=True, exist_ok=False)
    report = {"status": "PREFLIGHT", "backend": args.backend, "shutter_command_attempted": False,
              "commands": [], "python": sys.version, "physical_shutter_latency_ms": None}
    code = 2
    try:
        if os.name != "nt":
            raise RuntimeError("This diagnostic requires Windows")
        report["inventory"] = inventory()
        exe = find_executable(args.backend, args.exe)
        report["executable"] = str(exe) if exe else None
        if not exe:
            raise RuntimeError("digiCamControl utility not found. Installation requires operator approval.")
        devices = report["inventory"]["devices"]
        if len(devices) != 1 or not re.match(r"USB\\VID_04B0&PID_0443\\", devices[0]["InstanceId"], re.I):
            raise RuntimeError("Require exactly one connected Nikon, the original Z6 (04B0:0443)")
        if devices[0]["Status"] != "OK":
            raise RuntimeError("Nikon Windows device status is not OK")
        clients = report["inventory"]["clients"]
        if args.backend == "standalone" and clients:
            raise RuntimeError("Close camera-control/preview processes first: " + ", ".join(clients))
        if args.backend == "remote":
            serials = remote(exe, "list cameras", report["commands"]).splitlines()
            selected = remote(exe, "get camera", report["commands"])
            usb_serial = devices[0]["InstanceId"].rsplit("\\", 1)[-1].lstrip("0")
            if len(serials) != 1 or selected.lstrip("0") != usb_serial or serials[0] != selected:
                raise RuntimeError("DCC camera selection does not uniquely match the USB Z6")
            report["settings_before"] = remote(exe, "list camera", report["commands"])
            settings = dict(line.split("=", 1) for line in report["settings_before"].splitlines() if "=" in line)
            shutter = settings.get("camera.shutterspeed", "")
        else:
            properties_file = folder / "camera_properties.csv"
            result = run([str(exe), "/export", str(properties_file)], timeout=40)
            report["commands"].append(result)
            if result["returncode"] or not properties_file.exists():
                raise RuntimeError("Camera property export failed; see command log")
            with properties_file.open(encoding="utf-8-sig", newline="") as source:
                settings = dict(csv.reader(source))
            report["settings_before"] = settings
            shutter = settings.get("ShutterSpeed", "")
        if not args.capture:
            report["status"] = "PREFLIGHT_OK_NO_CAPTURE"
            code = 0
        else:
            if not shutter or shutter.strip().lower() in ("bulb", "time", "--"):
                raise RuntimeError("Set a timed shutter speed on the camera before this single-shot test; "
                                   "Bulb/Time requires a separate bounded exposure workflow.")
            if args.backend == "remote":
                command = [str(exe), "/c", "capturenoaf " + str(folder / "capture"), "/clean"]
            else:
                command = [str(exe), "/folder", str(folder), "/capturenoaf"]
            capture_once(command, folder, args.timeout, report)
            if args.backend == "remote":
                report["settings_after"] = remote(exe, "list camera", report["commands"])
                report["settings_snapshot_identical"] = report["settings_before"] == report["settings_after"]
            code = 0 if report["status"] == "CAPTURE_VERIFIED" else 3
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as exc:
        report["error"] = str(exc)
        report["status"] = ("ERROR_AFTER_CAPTURE_ATTEMPT" if report["shutter_command_attempted"]
                            else "PREFLIGHT_BLOCKED_NO_CAPTURE")
    finally:
        report_path = folder / "report.json"
        report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(json.dumps(report, indent=2))
        print("Report:", report_path)
    return code


if __name__ == "__main__":
    sys.exit(main())
