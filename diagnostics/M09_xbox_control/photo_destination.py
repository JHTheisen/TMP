"""Persist and inspect the dashboard's selected photo folder off the control loop."""
import json
import os
from pathlib import Path
import queue
import subprocess
import tempfile
import threading

from nikon_camera import writable_destination


def select_folder(initial):
    # The project's Windows Python distribution does not include Tk.
    script = """
    $ErrorActionPreference = 'Stop'
    Add-Type -AssemblyName System.Windows.Forms
    [Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
    $dialog = New-Object System.Windows.Forms.FolderBrowserDialog
    try {
        $dialog.Description = 'Select the Photo Destination'
        $dialog.SelectedPath = $env:M09_PHOTO_INITIAL_FOLDER
        if ($dialog.ShowDialog() -eq [System.Windows.Forms.DialogResult]::OK) {
            [Console]::WriteLine($dialog.SelectedPath)
        }
    } finally { $dialog.Dispose() }
    """
    result = subprocess.run(["powershell.exe", "-NoProfile", "-STA", "-Command", script],
                            env={**os.environ, "M09_PHOTO_INITIAL_FOLDER": initial},
                            capture_output=True, encoding="utf-8", errors="replace",
                            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or "Windows folder dialog failed")
    return result.stdout.rstrip("\r\n")


class PhotoDestination:
    def __init__(self, log_directory, override=None):
        root = Path(log_directory).expanduser().resolve()
        self.preferences = root / "photo_destination.json"
        self.default = root / "nikon_photos"
        self.initial = str(override or self.default)
        if override is None:
            try:
                saved = json.loads(self.preferences.read_text(encoding="utf-8"))["folder"]
                if isinstance(saved, str) and saved.strip():
                    self.initial = saved
            except (OSError, ValueError, TypeError, KeyError):
                pass
        self.status = "Checking destination…"
        self.free = None
        self._inspections = queue.SimpleQueue()
        self._dialogs = queue.SimpleQueue()
        self._checking = self._picking = False
        self._checked = self._edited = None
        self._next_check = self._edit_at = 0.0

    def update(self, text, now, *, editing=False):
        text = text.strip()
        if text != self._edited:
            self._edited, self._edit_at = text, now
            self.status, self.free = "Checking destination…", None
        if self._checking and not self._inspections.empty():
            checked, status, free = self._inspections.get_nowait()
            self._checking = False
            if checked == text:
                self.status, self.free = status, free
                self._checked, self._next_check = checked, now + 3.0
        if not text:
            self.status, self.free = "Enter a destination folder", None
        elif (not self._checking and (not editing or now - self._edit_at >= .4) and
              (text != self._checked or now >= self._next_check)):
            self._checking = True
            threading.Thread(target=self._inspect, args=(text, text != self._checked),
                             name="photo-folder-status", daemon=True).start()

    def _inspect(self, text, save):
        save_error = ""
        if save:
            staging = None
            try:
                with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=self.preferences.parent,
                                                 delete=False) as stream:
                    staging = Path(stream.name)
                    json.dump({"folder": text}, stream)
                staging.replace(self.preferences)
            except OSError as error:
                save_error = f" | Could not save preference: {error}"
            finally:
                if staging is not None:
                    try:
                        staging.unlink(missing_ok=True)
                    except OSError:
                        pass
        try:
            path = Path(text).expanduser().resolve()
            if path == self.default:
                path.mkdir(parents=True, exist_ok=True)
            free = writable_destination(path)
            status = "Available and writable"
        except (OSError, ValueError, RuntimeError) as error:
            status, free = str(error), None
        self._inspections.put((text, status + save_error, free))

    def browse(self, text):
        if not self._picking:
            self._picking = True
            threading.Thread(target=self._browse, args=(text,), name="photo-folder-picker", daemon=True).start()

    def _browse(self, text):
        try:
            path = Path(text).expanduser()
            initial = str(path if text and path.is_dir() else Path.home())
            self._dialogs.put((select_folder(initial), ""))
        except Exception as error:
            self._dialogs.put(("", f"Could not open folder picker: {error}"))

    def poll_browser(self):
        try:
            result = self._dialogs.get_nowait()
        except queue.Empty:
            return "", ""
        self._picking = False
        return result

    @staticmethod
    def open_folder(text):
        if not text.strip():
            raise ValueError("Enter a destination folder")
        os.startfile(str(Path(text.strip()).expanduser().resolve()))
