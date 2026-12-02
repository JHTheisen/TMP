"""Presentation-only pygame dashboard for the M09 host controller."""

from dataclasses import dataclass
import math
import textwrap
import time
from celestial_targets import SOLAR_TARGETS, STAR_TARGETS, TARGETS, TargetPreview
from stepped_playback import PhotoSettings


BG = (14, 18, 24)
PANEL = (25, 31, 40)
PANEL_ALT = (31, 39, 50)
TEXT = (230, 235, 242)
MUTED = (151, 164, 181)
ACCENT = (52, 191, 176)
BLUE = (76, 149, 255)
AMBER = (244, 184, 72)
RED = (225, 72, 80)
GREEN = (89, 203, 126)


@dataclass
class TextField:
    value: str = ""
    cursor: int = 0
    anchor: int | None = None

    def selection(self):
        if self.anchor is None or self.anchor == self.cursor:
            return None
        return tuple(sorted((self.anchor, self.cursor)))

    def replace_selection(self, value):
        selection = self.selection()
        if selection:
            start, end = selection
            self.value = self.value[:start] + value + self.value[end:]
            self.cursor = start + len(value)
        else:
            self.value = self.value[:self.cursor] + value + self.value[self.cursor:]
            self.cursor += len(value)
        self.anchor = None

    def key(self, pygame, event):
        ctrl = bool(event.mod & pygame.KMOD_CTRL)
        shift = bool(event.mod & pygame.KMOD_SHIFT)
        if ctrl and event.key == pygame.K_a:
            self.anchor, self.cursor = 0, len(self.value)
            return True
        if event.key in (pygame.K_LEFT, pygame.K_RIGHT, pygame.K_HOME, pygame.K_END):
            old = self.cursor
            if event.key == pygame.K_LEFT:
                self.cursor = max(0, self.cursor - 1)
            elif event.key == pygame.K_RIGHT:
                self.cursor = min(len(self.value), self.cursor + 1)
            elif event.key == pygame.K_HOME:
                self.cursor = 0
            else:
                self.cursor = len(self.value)
            if shift:
                self.anchor = old if self.anchor is None else self.anchor
            else:
                self.anchor = None
            return True
        if event.key in (pygame.K_BACKSPACE, pygame.K_DELETE):
            selection = self.selection()
            if selection:
                self.replace_selection("")
            elif event.key == pygame.K_BACKSPACE and self.cursor:
                self.value = self.value[:self.cursor - 1] + self.value[self.cursor:]
                self.cursor -= 1
            elif event.key == pygame.K_DELETE and self.cursor < len(self.value):
                self.value = self.value[:self.cursor] + self.value[self.cursor + 1:]
            self.anchor = None
            return True
        return False


class OperatorDashboard:
    """Owns layout and editor state; emits controller actions without sending data."""

    MIN_WIDTH = 820
    MIN_HEIGHT = 620

    def __init__(self, pygame, timing=None, clock=None):
        self.pygame = pygame
        self.timing = timing
        self.clock = clock or time.monotonic
        self.font = pygame.font.SysFont("segoeui", 17)
        self.small = pygame.font.SysFont("segoeui", 14)
        self.title = pygame.font.SysFont("segoeui", 28, True)
        self.mono = pygame.font.SysFont("consolas", 16)
        self.ra = TextField()
        self.dec = TextField()
        self.focused_field = None
        self.show_diagnostics = False
        self.notice = ""
        self.buttons = {}
        self.fields = {}
        self.show_targets = False
        self.selected_name = None
        self.target_preview = None
        self.target_snapshot = None
        self.show_photo = False
        self.photo_segments = TextField("8", 1)
        self.photo_settle = TextField("1.0", 3)
        self.photo_post = TextField("0.5", 3)
        self.photo_dry_run = False
        self.photo_exposure = TextField("0.0", 3)
        self.photo_folder = TextField()
        self.photo_destination_status = "Checking destination…"
        self.photo_destination_free = None
        self.photo_folder_keys = set()

    def toggle_diagnostics(self, visible=None):
        self.show_diagnostics = not self.show_diagnostics if visible is None else bool(visible)

    def blur_editor(self):
        self.focused_field = None
        self.pygame.key.stop_text_input()

    def _clipboard(self):
        try:
            self.pygame.scrap.init()
            value = self.pygame.scrap.get(self.pygame.SCRAP_TEXT)
            if not value:
                return ""
            if isinstance(value, bytes):
                value = value.decode("utf-8", errors="replace")
            return value.replace("\x00", "").strip()
        except (self.pygame.error, AttributeError):
            return ""

    def _paste(self, value):
        if self.focused_field == "photo_folder":
            self.photo_folder.replace_selection("".join(c for c in value if c.isprintable()))
            return
        value = " ".join(value.split())
        if self.focused_field and self.focused_field.startswith("photo_"):
            getattr(self, self.focused_field).replace_selection(value)
            return
        upper = value.upper()
        if upper.startswith("TRACK_RADEC "):
            value = value.split(None, 1)[1]
        parts = value.split()
        if len(parts) >= 2:
            self.ra.value, self.dec.value = parts[0], parts[1]
            self.ra.cursor, self.dec.cursor = len(self.ra.value), len(self.dec.value)
            self.ra.anchor = self.dec.anchor = None
            self.focused_field = "dec"
        elif self.focused_field:
            getattr(self, self.focused_field).replace_selection(value)

    def celestial_command(self):
        ra, dec = self.ra.value.strip(), self.dec.value.strip()
        if not ra or not dec:
            raise ValueError("Enter both RA and Dec before starting celestial tracking.")
        return f"TRACK_RADEC {ra} {dec}"

    def photo_settings(self):
        if not self.photo_dry_run and not self.photo_folder.value.strip():
            raise ValueError("Enter a photograph destination folder.")
        return PhotoSettings(int(self.photo_segments.value), float(self.photo_settle.value), float(self.photo_post.value),
                             dry_run=self.photo_dry_run,
                             exposure_seconds=float(self.photo_exposure.value) if self.photo_dry_run else 0.0,
                             destination=self.photo_folder.value.strip())

    def selected_target(self, now):
        if self.selected_name is None:
            raise ValueError("Select a celestial target first.")
        snapshot = self.target_snapshot
        if snapshot is None or now - snapshot.requested_at > TargetPreview.MAX_AGE:
            raise ValueError("Wait for a current target position; check observer settings and ephem installation.")
        if self.selected_name in snapshot.errors:
            raise ValueError(snapshot.errors[self.selected_name])
        horizontal = snapshot.positions[self.selected_name]
        if horizontal.below_horizon:
            raise ValueError(f"{self.selected_name} is below the horizon ({horizontal.altitude_deg:.1f} degrees).")
        return TARGETS[self.selected_name]

    def handle_events(self, events, raw_mode=False):
        actions = []
        pygame = self.pygame
        self.photo_folder_keys.clear()
        for event in events:
            if event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE and self.show_targets:
                self.show_targets = False
                continue
            if event.type == pygame.MOUSEBUTTONDOWN and getattr(event, "button", None) == 1:
                pos = event.pos
                selected = next((name for name, rect in self.fields.items() if rect.collidepoint(pos)), None)
                if selected and not raw_mode:
                    self.focused_field = selected
                    field = getattr(self, selected)
                    rect = self.fields[selected]
                    local_x = max(0, pos[0] - rect.x - 9) + getattr(field, "scroll", 0)
                    field.cursor = min(range(len(field.value) + 1),
                                       key=lambda index: abs(self.mono.size(field.value[:index])[0] - local_x))
                    field.anchor = None
                    pygame.key.start_text_input()
                    continue
                action = next((name for name, rect in self.buttons.items() if rect.collidepoint(pos)), None)
                if action:
                    if action == "targets":
                        self.show_targets = not self.show_targets
                        self.show_photo = False
                        self.blur_editor()
                    elif action == "photo_options":
                        self.show_photo = not self.show_photo
                        self.show_targets = False
                        self.blur_editor()
                    elif action.startswith("target:"):
                        self.selected_name = action.split(":", 1)[1]
                        self.notice = f"Selected {self.selected_name}; press GOTO / TRACK to start."
                    elif action == "diagnostics":
                        self.toggle_diagnostics()
                        # Diagnostics is presentation-only and never enters the
                        # controller action stream.
                    else:
                        actions.append(action)
                        self.blur_editor()
                    continue
                if self.focused_field:
                    self.blur_editor()
            if raw_mode or not self.focused_field:
                continue
            field = getattr(self, self.focused_field)
            folder = self.focused_field == "photo_folder"
            if event.type == pygame.TEXTINPUT:
                field.replace_selection("".join(c for c in event.text if c.isprintable() and (folder or not c.isspace())))
            elif event.type == pygame.KEYDOWN:
                if folder and event.key != pygame.K_F12:
                    self.photo_folder_keys.add(id(event))
                if event.key == pygame.K_TAB:
                    if self.focused_field.startswith("photo_"):
                        names = ("photo_segments", "photo_settle", "photo_post")
                        if self.photo_dry_run:
                            names += ("photo_exposure",)
                        names += ("photo_folder",)
                    else:
                        names = ("ra", "dec")
                    self.focused_field = names[(names.index(self.focused_field) + 1) % len(names)]
                elif event.key in (pygame.K_RETURN, pygame.K_KP_ENTER):
                    if folder:
                        self.blur_editor()
                    else:
                        actions.append("play_stepped" if self.focused_field.startswith("photo_") else "track")
                elif event.key == pygame.K_ESCAPE:
                    self.blur_editor()
                elif event.mod & pygame.KMOD_CTRL and event.key == pygame.K_v:
                    self._paste(self._clipboard())
                else:
                    field.key(pygame, event)
        return actions

    def _target_icon(self, screen, target, center):
        pygame = self.pygame
        x, y = center
        if target.kind == "star":
            points = [(x + math.sin(n * math.pi / 5) * (8 if n % 2 == 0 else 3),
                       y - math.cos(n * math.pi / 5) * (8 if n % 2 == 0 else 3)) for n in range(10)]
            pygame.draw.polygon(screen, (241, 224, 167), points)
            return
        colors = {"Sun": (255, 201, 77), "Moon": (210, 218, 226), "Mercury": (165, 157, 145),
                  "Venus": (228, 196, 138), "Mars": (218, 115, 82), "Jupiter": (209, 169, 133),
                  "Saturn": (226, 207, 156), "Uranus": (142, 214, 220), "Neptune": (89, 128, 228),
                  "Pluto": (186, 159, 143)}
        pygame.draw.circle(screen, colors[target.name], center, 8)
        if target.name == "Saturn":
            pygame.draw.ellipse(screen, colors[target.name], (x - 12, y - 4, 24, 8), 1)
        elif target.name == "Moon":
            pygame.draw.circle(screen, PANEL_ALT, (x + 4, y - 3), 7)
        elif target.name == "Jupiter":
            pygame.draw.line(screen, (150, 110, 90), (x - 6, y + 2), (x + 6, y + 2), 2)

    def _target_picker(self, screen, now, top):
        pygame = self.pygame
        panel = pygame.Rect(16, top, screen.get_width() - 32, 342)
        self._panel(screen, panel, PANEL_ALT)
        # Covered controls cannot receive clicks; STOP/ABORT stay visible/live.
        self.buttons = {name: rect for name, rect in self.buttons.items() if name in ("stop", "abort")}
        self.fields.clear()
        if self.target_preview is not None:
            self.target_snapshot = self.target_preview.poll(now)
        self._text(screen, self.font, "CHOOSE A CELESTIAL TARGET", (panel.x + 14, panel.y + 12))
        self._button(screen, "targets", "Close", pygame.Rect(panel.right - 86, panel.y + 8, 72, 30))
        snapshot = self.target_snapshot
        current = snapshot is not None and now - snapshot.requested_at <= TargetPreview.MAX_AGE
        tile_w = (panel.width - 28 - 4 * 8) // 5
        for targets, label, label_y, tile_y in (
                (SOLAR_TARGETS, "SOLAR SYSTEM", 49, 71), (STAR_TARGETS, "BRIGHT / REFERENCE STARS", 194, 216)):
            self._text(screen, self.small, label, (panel.x + 14, panel.y + label_y), MUTED)
            for index, target in enumerate(targets):
                rect = pygame.Rect(panel.x + 14 + (index % 5) * (tile_w + 8),
                                   panel.y + tile_y + (index // 5) * 58, tile_w, 52)
                self.buttons["target:" + target.name] = rect
                self._panel(screen, rect, PANEL)
                if target.name == self.selected_name:
                    pygame.draw.rect(screen, ACCENT, rect, 2, border_radius=8)
                horizontal = snapshot.positions.get(target.name) if current else None
                status, color = ("Unavailable" if current and target.name in snapshot.errors else "Checking..."), MUTED
                if horizontal is not None:
                    status = f"{'Below' if horizontal.below_horizon else 'Above'} {horizontal.altitude_deg:+.1f}\N{DEGREE SIGN}"
                    color = AMBER if horizontal.below_horizon else GREEN
                self._target_icon(screen, target, (rect.x + 17, rect.y + 16))
                self._text(screen, self.small, target.name, (rect.x + 32, rect.y + 6))
                self._text(screen, self.small, status, (rect.x + 10, rect.y + 29), color)
        selected = "Selected: " + (self.selected_name or "none")
        try:
            self.selected_target(now)
            ready = True
        except ValueError:
            ready = False
        self._text(screen, self.font, selected, (panel.x + 14, panel.y + 283), ACCENT)
        detail = ("Unrefracted horizon; positions refresh every 15 s." if ready else
                  "Choose an above-horizon target with a current position.")
        if self.target_preview is None:
            detail = "Set observer latitude/longitude to calculate target positions."
        elif current and self.selected_name in snapshot.errors:
            detail = snapshot.errors[self.selected_name]
        self._text(screen, self.small, detail[:85], (panel.x + 14, panel.y + 311), MUTED)
        self._button(screen, "track_selected", "GOTO / TRACK",
                     pygame.Rect(panel.right - 158, panel.y + 280, 144, 36), ACCENT if ready else PANEL)

    @staticmethod
    def _health(fields, received_at, now):
        if received_at is None:
            return "NO REPORT", RED
        try:
            age = float(fields.get("age_ms", 0)) / 1000.0 + max(0, now - received_at)
        except (TypeError, ValueError):
            return "UNKNOWN", MUTED
        if not math.isfinite(age) or age > 2.0:
            return "STALE", AMBER
        if (fields.get("available") == "NO" or fields.get("valid") == "NO" or
                fields.get("magnet_good") == "NO"):
            return "DEGRADED", AMBER
        if fields.get("available") == "YES" and fields.get("valid") == "YES":
            return "OK", GREEN
        return "UNKNOWN", MUTED

    @staticmethod
    def _encoder_orientation(fields, received_at, now):
        """Display measured, calibrated axes only; roll is not measured."""
        if (received_at is None or fields.get("available") != "YES" or
                fields.get("has_sample") != "YES" or fields.get("valid") == "NO" or
                fields.get("protocol") != "2" or fields.get("feedback") != "AS5600"):
            return "UNAVAILABLE", None
        try:
            age = float(fields["age_ms"]) / 1000.0
        except (KeyError, TypeError, ValueError, OverflowError):
            return "UNAVAILABLE", None
        if not math.isfinite(age) or age < 0:
            return "UNAVAILABLE", None
        if fields.get("fresh") == "NO" or age + max(0, now - received_at) > 2.0:
            return "STALE", None
        if fields.get("north_set") != "YES" or fields.get("level_set") != "YES":
            return "CALIBRATE", None
        if fields.get("fresh") != "YES" or fields.get("pitch_axis") != "PITCH":
            return "UNAVAILABLE", None
        try:
            angles = tuple(float(fields[key]) for key in ("physical_pitch", "heading"))
        except (KeyError, TypeError, ValueError, OverflowError):
            return "UNAVAILABLE", None
        if not all(math.isfinite(value) and lower <= value <= upper
                   for value, (lower, upper) in zip(angles, ((-180, 180), (0, 360)))):
            return "UNAVAILABLE", None
        return "LIVE", angles

    def _text(self, surface, font, value, pos, color=TEXT):
        surface.blit(font.render(str(value), True, color), pos)

    def _panel(self, surface, rect, color=PANEL):
        self.pygame.draw.rect(surface, color, rect, border_radius=8)

    def _button(self, surface, name, label, rect, color=PANEL_ALT):
        self.buttons[name] = rect
        self.pygame.draw.rect(surface, color, rect, border_radius=6)
        rendered = self.font.render(label, True, TEXT)
        surface.blit(rendered, rendered.get_rect(center=rect.center))

    def _field(self, surface, name, label, field, rect):
        self.fields[name] = rect
        active = self.focused_field == name
        self.pygame.draw.rect(surface, (38, 48, 61), rect, border_radius=5)
        self.pygame.draw.rect(surface, ACCENT if active else (71, 83, 99), rect, 2, border_radius=5)
        self._text(surface, self.small, label, (rect.x + 9, rect.y + 5), MUTED)
        value = field.value or {"ra": "18:36:56.3", "dec": "+38:47:01"}.get(name, "")
        color = TEXT if field.value else MUTED
        old_clip = surface.get_clip()
        surface.set_clip(old_clip.clip(rect.inflate(-16, 0)))
        offset = self.mono.size(field.value[:field.cursor])[0]
        field.scroll = max(0, offset - rect.width + 22) if active else 0
        self._text(surface, self.mono, value, (rect.x + 9 - field.scroll, rect.y + 25), color)
        if active:
            cursor_x = rect.x + 9 + offset - field.scroll
            self.pygame.draw.line(surface, TEXT, (cursor_x, rect.y + 24), (cursor_x, rect.bottom - 8), 2)
        surface.set_clip(old_clip)

    def draw(self, screen, *, now, session, auto, joystick_name, serial_label, yaw, pitch,
             carriage, centered, raw_axes, input_notice, log_label, display_frozen,
             diagnostic_lines, response_lines):
        pygame = self.pygame
        width, height = screen.get_size()
        screen.fill(BG)
        self.buttons.clear()
        self.fields.clear()

        # Keep this first rendered string for existing display-freeze observers.
        live_line = ("DISPLAY FROZEN | F3: resume latest | Controls, serial and logging remain LIVE"
                     if display_frozen else
                     "DISPLAY LIVE | F3: freeze diagnostic values and scrolling responses only")
        self._text(screen, self.small, live_line, (16, 8), BG if not display_frozen else (35, 30, 15))
        if display_frozen:
            pygame.draw.rect(screen, AMBER, (0, 0, width, 30))
            self._text(screen, self.small, live_line, (16, 8), (35, 30, 15))

        margin, gap = 16, 12
        top = 40
        header = pygame.Rect(margin, top, width - 2 * margin, 74)
        self._panel(screen, header)
        mode = auto.phase if auto.busy or auto.action == "celestial" else session.firmware_phase
        mode = mode or "UNKNOWN"
        autonomous = auto.busy or session.auto_mode
        self._text(screen, self.small, "MODE", (header.x + 16, header.y + 10), MUTED)
        self._text(screen, self.title, mode, (header.x + 16, header.y + 29), ACCENT if autonomous else TEXT)
        state_label = "AUTONOMOUS" if autonomous else ("MANUAL ACTIVE" if session.state == "active" else "MANUAL READY")
        self._text(screen, self.font, state_label, (header.x + min(390, width // 3), header.y + 18),
                   BLUE if autonomous else GREEN)
        self._text(screen, self.small, session.readiness_note, (header.x + min(390, width // 3), header.y + 43), MUTED)
        self._button(screen, "stop", "STOP", pygame.Rect(header.right - 214, header.y + 12, 92, 50), RED)
        self._button(screen, "abort", "ABORT", pygame.Rect(header.right - 110, header.y + 12, 94, 50), (133, 43, 52))

        cards_y = header.bottom + gap
        card_w = max(150, (width - 2 * margin - 3 * gap) // 4)
        cards = [pygame.Rect(margin + i * (card_w + gap), cards_y, card_w, 88) for i in range(4)]
        for rect in cards:
            self._panel(screen, rect)
        orientation_status, angles = self._encoder_orientation(session.sensor_fields, session.sensor_status_at, now)
        heading = f"{angles[1]:.3f}°" if angles else "--"
        physical_pitch = f"{angles[0]:.3f}°" if angles else "--"
        self._text(screen, self.small, "YAW", (cards[0].x + 12, cards[0].y + 10), MUTED)
        self._text(screen, self.title, heading, (cards[0].x + 12, cards[0].y + 36))
        self._text(screen, self.small, f"stick {yaw:+d}", (cards[0].right - 90, cards[0].y + 12), MUTED)
        self._text(screen, self.small, "PITCH", (cards[1].x + 12, cards[1].y + 10), MUTED)
        self._text(screen, self.title, physical_pitch, (cards[1].x + 12, cards[1].y + 36))
        self._text(screen, self.small, f"stick {pitch:+d}", (cards[1].right - 90, cards[1].y + 12), MUTED)
        self._text(screen, self.small, "AS5600 REFERENCES", (cards[2].x + 12, cards[2].y + 6), MUTED)
        self._text(screen, self.font, orientation_status, (cards[2].x + 12, cards[2].y + 25), GREEN if angles else AMBER)
        for i, (key, label) in enumerate((("north_set", "NORTH"), ("level_set", "LEVEL"))):
            value = session.sensor_fields.get(key, "NO")
            self._text(screen, self.small, f"{label}: {'SET' if value == 'YES' else 'REQUIRED'}",
                       (cards[2].x + 12, cards[2].y + 48 + i * 20), GREEN if value == "YES" else AMBER)

        enc_a, enc_a_color = self._health(session.encoder_fields.get("A", {}), session.encoder_status_at.get("A"), now)
        enc_b, enc_b_color = self._health(session.encoder_fields.get("B", {}), session.encoder_status_at.get("B"), now)
        self._text(screen, self.small, "ROLL", (cards[3].x + 12, cards[3].y + 7), MUTED)
        self._text(screen, self.font, "UNAVAILABLE", (cards[3].x + 12, cards[3].y + 28), TEXT)
        compact_health = {"NO REPORT": "--", "DEGRADED": "WARN", "UNKNOWN": "?"}
        encoder_summary = (f"ENC Y:{compact_health.get(enc_a, enc_a)}  "
                           f"P:{compact_health.get(enc_b, enc_b)}")
        encoder_color = RED if RED in (enc_a_color, enc_b_color) else (AMBER if AMBER in (enc_a_color, enc_b_color) else GREEN)
        self._text(screen, self.small, encoder_summary, (cards[3].x + 12, cards[3].y + 67), encoder_color)

        celestial_y = cards_y + cards[0].height + gap
        celestial = pygame.Rect(margin, celestial_y, width - 2 * margin, 156)
        self._panel(screen, celestial)
        active = auto.action == "celestial"
        quality = auto.tracking_quality(now) if active else ""
        labels = {"ACQUIRING": "CELESTIAL ACQUISITION", "STABLE": "TRACK STABLE", "SETTLING": "TRACK ACTIVE · SETTLING",
                  "BRAKING": "TRACK DEGRADED · BRAKING", "RATE_LIMITED": "TRACK DEGRADED · RATE LIMITED",
                  "NO_PROGRESS": "TRACK DEGRADED · NO PROGRESS", "FEEDBACK_LOST": "TRACK DEGRADED · ENCODER",
                  "STOPPING": "TRACK STOPPING", "UNKNOWN": "TRACK ACTIVE · UNCONFIRMED"}
        celestial_label = labels.get(quality, "TRACK ACTIVE · UNCONFIRMED") if active else "CELESTIAL TARGET"
        self._text(screen, self.font, celestial_label, (celestial.x + 14, celestial.y + 12),
                   GREEN if quality == "STABLE" else AMBER if active else TEXT)
        self._button(screen, "targets", "Choose target", pygame.Rect(celestial.right - 138, celestial.y + 8, 124, 30))
        if active and session.celestial_fields.get("feedback") == "AS5600":
            available = session.celestial_fields.get("encoder") == "AVAILABLE" and quality != "FEEDBACK_LOST"
            source = "AS5600 ENCODER FEEDBACK" if available else "AS5600 FEEDBACK UNAVAILABLE"
            self._text(screen, self.small, source, (celestial.x + 340, celestial.y + 16), MUTED if available else AMBER)
        self._text(screen, self.small, auto.celestial_status or "No active celestial target", (celestial.x + 14, celestial.y + 42), MUTED)
        field_y = celestial.y + 68
        track_width = 140
        field_gap = 10
        available = celestial.width - 28 - 2 * track_width - 2 * field_gap
        field_width = max(170, (available - field_gap) // 2)
        self._field(screen, "ra", "RIGHT ASCENSION (hours)", self.ra,
                    pygame.Rect(celestial.x + 14, field_y, field_width, 66))
        self._field(screen, "dec", "DECLINATION (degrees)", self.dec,
                    pygame.Rect(celestial.x + 14 + field_width + field_gap, field_y, field_width, 66))
        self._button(screen, "track_here", "TRACK HERE",
                     pygame.Rect(celestial.right - 2 * track_width - field_gap - 14,
                                 field_y, track_width, 66), BLUE)
        self._button(screen, "track", "TRACK RA/DEC",
                     pygame.Rect(celestial.right - track_width - 14, field_y, track_width, 66), ACCENT)

        controls_y = celestial.bottom + gap
        controls = pygame.Rect(margin, controls_y, width - 2 * margin, 102)
        self._panel(screen, controls)
        self._text(screen, self.small, auto.photo_progress if auto.stepped is not None else "OPERATOR CONTROLS",
                   (controls.x + 14, controls.y + 10), MUTED)
        self._button(screen, "photo_options", "Stepped photos...", pygame.Rect(controls.right - 164, controls.y + 3, 150, 27))
        labels = [("set_north", "SET NORTH"), ("set_level", "SET LEVEL"), ("level", "LEVEL"), ("north", "NORTH"), ("capture_a", "CAPTURE A"),
                  ("capture_b", "CAPTURE B"), ("return_a", "RETURN A"), ("play", "PLAY A→B")]
        button_gap = 8
        button_w = (controls.width - 28 - button_gap * (len(labels) - 1)) // len(labels)
        for i, (name, label) in enumerate(labels):
            self._button(screen, name, label,
                         pygame.Rect(controls.x + 14 + i * (button_w + button_gap), controls.y + 35, button_w, 48))
        captures = " | ".join(f"{slot}={auto.frames[slot].steps if slot in auto.frames else 'not saved'}" for slot in ("A", "B"))
        self._text(screen, self.small, f"Keyframes: {captures} | {auto.duration}s | {auto.increment}°", (controls.x + 14, controls.bottom - 17), MUTED)

        footer_y = controls.bottom + gap
        footer_h = max(42, height - footer_y - margin)
        footer = pygame.Rect(margin, footer_y, width - 2 * margin, footer_h)
        self._panel(screen, footer)
        self._button(screen, "diagnostics", "Hide diagnostics" if self.show_diagnostics else "Show diagnostics",
                     pygame.Rect(footer.right - 160, footer.y + 8, 146, 32))
        self._text(screen, self.small, f"Controller: {joystick_name} | Serial: {serial_label} | centered={centered}",
                   (footer.x + 14, footer.y + 10), TEXT)
        self._text(screen, self.small, input_notice, (footer.x + 14, footer.y + 33), MUTED)
        # Preserve the discoverable keyboard/gamepad bindings in the compact view.
        self._text(screen, self.small, "A (0): LEVEL pitch | Y (3): NORTH yaw | Home (10): Play A->B | Space/F12: STOP | B/X: abort",
                   (footer.x + 14, footer.y + 54), MUTED)

        if raw_mode := session.raw_mode:
            self._text(screen, self.font, "RAW MODE — JOG DISABLED", (footer.x + 14, footer.y + 77), AMBER)
            self._text(screen, self.mono, "> " + session.raw_text + "_", (footer.x + 14, footer.y + 101), TEXT)

        if self.show_targets:
            self._target_picker(screen, now, celestial_y)
        if self.show_photo:
            panel = pygame.Rect(16, celestial_y, width - 32, 388)
            self._panel(screen, panel, PANEL_ALT)
            self.buttons = {name: rect for name, rect in self.buttons.items() if name in ("stop", "abort")}
            self.fields.clear()
            self._text(screen, self.font, "STEPPED KEYFRAMES / STILL PHOTOS", (panel.x + 14, panel.y + 14))
            self._button(screen, "photo_options", "Close", pygame.Rect(panel.right - 86, panel.y + 8, 72, 30))
            checkbox = pygame.Rect(panel.x + 14, panel.y + 42, 18, 18)
            self.buttons["photo_dry_run"] = pygame.Rect(checkbox.x, checkbox.y - 3, 92, 24)
            pygame.draw.rect(screen, ACCENT if self.photo_dry_run else MUTED, checkbox, 2, border_radius=3)
            if self.photo_dry_run:
                pygame.draw.lines(screen, ACCENT, False,
                                  ((checkbox.x + 4, checkbox.y + 9), (checkbox.x + 8, checkbox.y + 13),
                                   (checkbox.x + 14, checkbox.y + 5)), 2)
            self._text(screen, self.small, "Dry Run", (checkbox.right + 8, checkbox.y - 1))
            mode_text = "Live motors, simulated exposures" if self.photo_dry_run else "Camera mode | Nikon Z6"
            self._text(screen, self.small, mode_text, (checkbox.x + 116, checkbox.y - 1), MUTED)
            photo_fields = [("photo_segments", "SEGMENTS (1-64)"), ("photo_settle", "SETTLE DELAY (seconds)"),
                            ("photo_post", "AFTER EXPOSURE (seconds)")]
            if self.photo_dry_run:
                photo_fields.append(("photo_exposure", "SIMULATED EXP. (seconds)"))
            field_w = (panel.width - 28 - 10 * (len(photo_fields) - 1)) // len(photo_fields)
            for index, (name, label) in enumerate(photo_fields):
                self._field(screen, name, label, getattr(self, name),
                            pygame.Rect(panel.x + 14 + index * (field_w + 10), panel.y + 68, field_w, 51))
            self._field(screen, "photo_folder", "Photo Destination", self.photo_folder,
                        pygame.Rect(panel.x + 14, panel.y + 126, panel.width - 231, 51))
            self._button(screen, "photo_browse", "Browse…", pygame.Rect(panel.right - 207, panel.y + 137, 88, 31))
            self._button(screen, "photo_open", "Open Folder", pygame.Rect(panel.right - 111, panel.y + 137, 97, 31))
            free = self.photo_destination_free
            disk = "Free space unknown" if free is None else f"{free / 1024**3:.1f} GiB free"
            left = panel.x + 14
            self._text(screen, self.small, f"{disk}  |  {self.photo_destination_status}", (left, panel.y + 183),
                       GREEN if free is not None else AMBER)
            phase, plan = auto.phase, auto.stepped
            dry_run = plan.settings.dry_run if plan is not None else self.photo_dry_run
            status = auto.photo_camera_status
            operation = auto.photo_outcome or "Ready to start"
            camera = status.get("ready", "Checking camera")
            counter = ""
            if plan is not None:
                operation = {
                    "PREFLIGHT_STOP": "Stopping for preflight", "SNAPSHOT": "Checking stopped position",
                    "PHOTO_PREFLIGHT": "Checking camera", "KEYMOVE_PREPARED": "Advancing to next waypoint",
                    "KEYMOVE_PENDING": "Starting waypoint movement", "KEYMOVE_ACTIVE": "Moving to waypoint",
                    "RETURN_WAIT": "Confirming return to A", "AT_A_SETTLE": "Settling at A",
                    "PHOTO_READY_WAIT": "Confirming waypoint stop", "PHOTO_SETTLE": "Settling",
                    "PHOTO_CAPTURE": "Simulating exposure" if dry_run else camera,
                    "PHOTO_POST": "Post-shot delay", "PHOTO_CAMERA_WAIT": "Waiting for camera",
                    "PHOTO_DRAIN": "Finishing final photo",
                }.get(phase, "Preparing stepped photos")
                if phase.startswith("KEYMOVE") and auto.purpose == "return":
                    operation = "Returning to A"
                if auto.purpose == "photo":
                    waypoint = plan.index if phase in ("PHOTO_CAPTURE", "PHOTO_POST", "PHOTO_DRAIN") else plan.index + 1
                    counter = f"  |  Waypoint {waypoint}/{plan.settings.segments}"
                if auto.camera_pending is not None and hasattr(auto.camera_pending, "segment"):
                    counter += f"  |  Photo {auto.camera_pending.segment}/{plan.settings.segments}"
                counter += f"  |  {max(0, now - auto.photo_start_at):.1f}s elapsed" if auto.photo_start_at is not None else ""
            values = [operation + counter]
            if not dry_run and plan is not None:
                exposure = f"Exposure  {status.get('exposure', 'Waiting')}"
                delay = status.get("delay", "Unknown")
                if delay != "Unknown":
                    exposure += f"     Release delay  {delay}"
                values.extend([camera if camera != operation else exposure,
                               f"Download  {status.get('download', 'Waiting')}     Verification  {status.get('verify', 'Waiting')}"])
            for index, value in enumerate(values):
                self._text(screen, self.small, value, (left, panel.y + 205 + 18 * index))
            summary = auto.photo_timing or f"Requested motion {auto.duration}s"
            self._text(screen, self.small, summary, (left, panel.y + 264), MUTED)
            estimate = auto.photo_estimate or ("Total estimate available after the first photo" if plan is not None and not dry_run else "")
            self._text(screen, self.small, estimate, (left, panel.y + 283), MUTED)
            message = auto.photo_error or self.notice or auto.note
            for index, line in enumerate(textwrap.wrap(message, width=max(65, (panel.width - 28) // 8))[:2]):
                self._text(screen, self.small, line, (left, panel.y + 302 + index * 17),
                           AMBER if auto.photo_error else MUTED)
            progress = auto.photo_progress
            if progress and auto.stepped is None:
                progress = "Last run | " + progress
            self._text(screen, self.font, progress, (panel.x + 14, panel.bottom - 42))
            self._button(screen, "play_stepped", "START STEPPED", pygame.Rect(panel.right - 178, panel.bottom - 50, 164, 36), ACCENT)

        if self.show_diagnostics:
            # A full overlay keeps verbose telemetry readable without growing
            # the ordinary dashboard or allowing it to run off-screen.
            # Only overlay controls remain clickable. The visible Hide button
            # overlaps the covered ABORT button at common window sizes.
            self.buttons.clear()
            self.fields.clear()
            overlay = pygame.Rect(margin, 40, width - 2 * margin, height - 40 - margin)
            self._panel(screen, overlay, (18, 23, 30))
            self._text(screen, self.title, "Diagnostics", (overlay.x + 16, overlay.y + 12), TEXT)
            self._text(screen, self.small, "F3 freezes displayed values only; control, serial, and logging remain live.",
                       (overlay.x + 16, overlay.y + 47), MUTED)
            self._button(screen, "diagnostics", "Hide diagnostics",
                         pygame.Rect(overlay.right - 160, overlay.y + 12, 146, 34))
            y = overlay.y + 76
            columns = max(30, (overlay.width - 28) // max(8, self.small.size("M")[0]))
            rows = []
            development = [
                f"Live commands: yaw={yaw:+d} pitch={pitch:+d} carriage={carriage:+d} centered={centered}",
                "Raw axes: " + "  ".join(f"{index}:{value:+.3f}" for index, value in enumerate(raw_axes)),
                f"Session log: {log_label}",
            ]
            for line in development + [""] + list(diagnostic_lines) + [""] + list(response_lines):
                rows.extend(textwrap.wrap(line, columns) or [""])
            available_rows = max(0, (overlay.bottom - y - 8) // 18)
            for row in rows[-available_rows:]:
                self._text(screen, self.small, row, (overlay.x + 14, y), MUTED)
                y += 18

        flip_started = self.clock()
        pygame.display.flip()
        if self.timing is not None:
            self.timing("pygame.display.flip", self.clock() - flip_started)

