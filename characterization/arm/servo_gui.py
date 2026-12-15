"""6-slider Python GUI + ID/Zero/Limit Setup for 6 SO-101 ST3215 servos via ESP8266 USB bridge.

Run:
    C:\\Users\\ferna\\.venvs\\omni-robot-sim\\Scripts\\python.exe servo_gui.py [--port COM14]
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
from pathlib import Path
import sys
import time

import pygame

from feetech import (
    SO101_JOINTS,
    TICKS,
    FeetechBus,
    ServoStatus,
    find_esp_port,
    find_servo_port,
    link_baud,
    ticks_to_deg,
)

HERE = Path(__file__).resolve().parent
CAL_PATH = HERE / "so101_calibration.json"

BG = (22, 24, 29)
PANEL = (32, 36, 44)
TRACK = (52, 57, 68)
TRACK_FILL = (66, 135, 245)
THUMB = (230, 236, 245)
THUMB_ACTIVE = (120, 180, 255)
MEASURED_MARK = (80, 220, 140)
TEXT = (232, 236, 242)
MUTED = (148, 156, 170)
OK_GREEN = (72, 200, 120)
WARN_AMBER = (240, 180, 70)
ERR_RED = (235, 90, 90)
BTN_BG = (48, 54, 66)
BTN_HOVER = (64, 72, 88)
BTN_ON = (42, 118, 76)
BTN_SETUP = (62, 92, 150)


@dataclass
class Slider:
    sid: int
    label: str
    vmin: int
    vmax: int
    value: int
    rect: pygame.Rect
    dragging: bool = False

    def norm(self, v: int | float) -> float:
        if self.vmax <= self.vmin:
            return 0.0
        return max(0.0, min(1.0, (v - self.vmin) / (self.vmax - self.vmin)))

    def set_from_x(self, x: int) -> bool:
        t = max(0.0, min(1.0, (x - self.rect.x) / max(1, self.rect.w)))
        new_val = round(self.vmin + t * (self.vmax - self.vmin))
        if new_val != self.value:
            self.value = new_val
            return True
        return False


@dataclass
class Button:
    key: str
    label: str
    rect: pygame.Rect
    active: bool = False


class ArmGui:
    def __init__(self, port_name: str | None = None) -> None:
        self.port_name = port_name or find_esp_port() or "COM14"
        self.bus: FeetechBus | None = None
        self.bridge_ok = False
        self.torque_on = False
        self.setup_mode = False
        self.recording_limits = False
        self.dirty = False
        self.online_ids: set[int] = set()
        self.found_any_ids: list[int] = []
        self.source_id = 1
        self.statuses: dict[int, ServoStatus] = {}
        self.eeprom_offsets: dict[int, int] = {}
        self.drive_modes: dict[int, int] = {sid: 0 for sid, _ in SO101_JOINTS}
        self.range_min: dict[int, int] = {sid: 0 for sid, _ in SO101_JOINTS}
        self.range_max: dict[int, int] = {sid: TICKS - 1 for sid, _ in SO101_JOINTS}
        self.status_msg = "Disconnected"
        self.last_tx_time = 0.0
        self.last_poll_time = 0.0
        self.active_slider_idx = 0

        self.sliders: list[Slider] = []
        for i, (sid, name) in enumerate(SO101_JOINTS):
            self.sliders.append(
                Slider(
                    sid=sid,
                    label=f"ID {sid}: {name}",
                    vmin=0,
                    vmax=TICKS - 1,
                    value=2048,
                    rect=pygame.Rect(240, 162 + i * 70, 480, 22),
                )
            )
        self.speed_slider = Slider(
            sid=0,
            label="Move Speed (ticks/s)",
            vmin=0,
            vmax=2400,
            value=800,
            rect=pygame.Rect(240, 162 + 6 * 70 + 8, 480, 18),
        )

        self.top_buttons = [
            Button("connect", "Connect", pygame.Rect(24, 52, 130, 34)),
            Button("ping", "Ping 1-6", pygame.Rect(164, 52, 110, 34)),
            Button("torque", "Torque: OFF", pygame.Rect(284, 52, 136, 34)),
            Button("center", "Center (2048)", pygame.Rect(430, 52, 138, 34)),
            Button("sync", "Read -> Sliders", pygame.Rect(578, 52, 148, 34)),
            Button("setup_tab", "Setup / Cal", pygame.Rect(790, 52, 166, 34)),
        ]

        self.setup_buttons = [
            Button("scan_any", "Scan Bus (0-252)", pygame.Rect(24, 100, 162, 32)),
            Button("src_dec", "-", pygame.Rect(198, 100, 30, 32)),
            Button("src_inc", "+", pygame.Rect(326, 100, 30, 32)),
            Button("rec_limits", "Rec Min/Max: OFF", pygame.Rect(370, 100, 162, 32)),
            Button("reset_limits", "Reset Min/Max", pygame.Rect(542, 100, 128, 32)),
            Button("zero_all", "Zero All (1-6)", pygame.Rect(680, 100, 138, 32)),
            Button("save_json", "Save JSON", pygame.Rect(828, 100, 128, 32)),
        ]

        self.row_buttons: list[Button] = []
        for i, (sid, _) in enumerate(SO101_JOINTS):
            ry = 152 + i * 70
            self.row_buttons.extend([
                Button(f"set_id:{sid}", f"Set ID->{sid}", pygame.Rect(528, ry, 100, 34)),
                Button(f"zero:{sid}", "Zero=2048", pygame.Rect(636, ry, 100, 34)),
                Button(f"dir:{sid}", "Dir: +1", pygame.Rect(744, ry, 86, 34)),
                Button(f"lim:{sid}", "EEPROM Lim", pygame.Rect(838, ry, 106, 34)),
            ])

    def connect(self) -> None:
        self.disconnect()
        port = self.port_name or find_esp_port()
        if not port:
            self.status_msg = "No serial port found"
            return
        self.port_name = port
        try:
            kind = (find_servo_port(port) or (port, "esp8266"))[1]
            self.bus = FeetechBus.open(port, link_baud(kind))
            time.sleep(0.25)
            self.bridge_ok = kind == "waveshare" or self.bus.probe_bridge()   # the adapter has no handshake
            self.scan_and_sync()
        except Exception as exc:
            self.bus = None
            self.bridge_ok = False
            self.status_msg = f"Open {port} failed: {exc}"

    def disconnect(self) -> None:
        if self.bus is not None:
            try:
                if self.torque_on:
                    self.bus.set_torque([s.sid for s in self.sliders], False)
            except Exception:
                pass
            try:
                self.bus.close()
            except Exception:
                pass
        self.bus = None
        self.torque_on = False
        self.recording_limits = False
        self.online_ids.clear()
        self.statuses.clear()
        self.eeprom_offsets.clear()
        self.status_msg = "Disconnected"

    def scan_and_sync(self) -> None:
        if not self.bus:
            return
        ids = [s.sid for s in self.sliders]
        found = set(self.bus.scan(ids))
        self.online_ids = found
        self.poll_status(sync_sliders=True)
        for sid in sorted(found):
            ofs = self.bus.read_homing_offset(sid)
            if ofs is not None:
                self.eeprom_offsets[sid] = ofs
        if found:
            self.status_msg = f"Found servos: {sorted(found)}"
        elif self.bridge_ok:
            self.status_msg = f"ESP8266 bridge OK on {self.port_name}; no servos 1-6 replied (check D4, GND, PSU or Scan 0-252)"
        else:
            self.status_msg = f"Opened {self.port_name}, but bridge did not respond (reflash esp8266_bridge?)"

    def scan_any_bus(self) -> None:
        if not self.bus:
            self.status_msg = "Connect first"
            return
        self.status_msg = "Scanning IDs 0..252..."
        found = self.bus.scan(range(0, 253), timeout_s=0.005)
        self.found_any_ids = found
        if found:
            self.source_id = found[0]
            self.online_ids.update(i for i in found if 1 <= i <= 6)
            self.poll_status(sync_sliders=True)
            self.status_msg = f"Bus scan found IDs: {found} (Src ID set to {self.source_id})"
        else:
            self.status_msg = "Bus scan (0-252): no servos replied (check D4, GND, and servo PSU)"

    def poll_status(self, sync_sliders: bool = False) -> None:
        if not self.bus:
            return
        target_ids = sorted(self.online_ids) if self.online_ids else [s.sid for s in self.sliders]
        for sid in target_ids:
            st = self.bus.read_status(sid)
            if st is not None:
                self.online_ids.add(sid)
                self.statuses[sid] = st
                if self.recording_limits and sid in self.range_min:
                    if self.range_min[sid] == 0 and self.range_max[sid] == TICKS - 1:
                        self.range_min[sid] = st.position
                        self.range_max[sid] = st.position
                    else:
                        self.range_min[sid] = min(self.range_min[sid], st.position)
                        self.range_max[sid] = max(self.range_max[sid], st.position)
                if sync_sliders:
                    for sl in self.sliders:
                        if sl.sid == sid and not sl.dragging:
                            sl.value = max(sl.vmin, min(sl.vmax, st.position))

    def set_torque(self, enable: bool) -> None:
        if not self.bus:
            self.status_msg = "Connect first"
            return
        if enable:
            self.recording_limits = False
            self.poll_status(sync_sliders=True)
        ids = [s.sid for s in self.sliders]
        self.bus.set_torque(ids, enable)
        self.torque_on = enable
        if enable:
            self.dirty = True
            self.status_msg = "Torque ON (sliders drive servos)"
        else:
            self.status_msg = "Torque OFF (servos free)"

    def assign_servo_id(self, new_id: int) -> None:
        if not self.bus:
            self.status_msg = "Connect first"
            return
        if self.torque_on:
            self.set_torque(False)
        old_id = self.source_id
        if not self.bus.ping(old_id, timeout_s=0.015):
            self.status_msg = f"No servo at Src ID {old_id} (plug ONE servo and Scan Bus)"
            return
        ok = self.bus.set_id(old_id, new_id)
        if ok:
            self.online_ids.discard(old_id)
            self.statuses.pop(old_id, None)
            self.eeprom_offsets.pop(old_id, None)
            self.online_ids.add(new_id)
            self.source_id = new_id
            ofs = self.bus.read_homing_offset(new_id)
            if ofs is not None:
                self.eeprom_offsets[new_id] = ofs
            self.poll_status(sync_sliders=True)
            self.status_msg = f"Assigned ID {old_id} -> {new_id} in EEPROM (verified)"
        else:
            self.status_msg = f"Failed to verify new ID {new_id} from {old_id}"

    def zero_servo_here(self, sid: int) -> bool:
        if not self.bus:
            self.status_msg = "Connect first"
            return False
        if self.torque_on:
            self.set_torque(False)
        if not self.bus.ping(sid, timeout_s=0.015):
            self.status_msg = f"ID {sid} did not reply"
            return False
        ok, pos, ofs = self.bus.set_zero_here(sid)
        if ok:
            if ofs is not None:
                self.eeprom_offsets[sid] = ofs
            self.poll_status(sync_sliders=True)
            self.status_msg = f"ID {sid} zeroed: pos={pos}, EEPROM homing_offset={ofs}"
            return True
        self.status_msg = f"ID {sid} zero command sent, no readback"
        return False

    def zero_all_online(self) -> None:
        if not self.bus:
            self.status_msg = "Connect first"
            return
        ids = sorted(self.online_ids)
        if not ids:
            self.status_msg = "No online servos 1-6 found (click Ping 1-6 first)"
            return
        done = [sid for sid in ids if self.zero_servo_here(sid)]
        self.status_msg = f"Zeroed {len(done)}/{len(ids)} servos to 2048: {done}"

    def write_eeprom_limits(self, sid: int) -> None:
        if not self.bus:
            self.status_msg = "Connect first"
            return
        if self.torque_on:
            self.set_torque(False)
        lo, hi = self.range_min[sid], self.range_max[sid]
        ok = self.bus.set_angle_limits(sid, lo, hi)
        self.status_msg = f"ID {sid} EEPROM limits [{lo}..{hi}] {'saved' if ok else 'failed verify'}"

    def save_calibration_json(self) -> None:
        data: dict[str, dict[str, int]] = {}
        for sid, name in SO101_JOINTS:
            data[name] = {
                "id": sid,
                "drive_mode": self.drive_modes[sid],
                "homing_offset": self.eeprom_offsets.get(sid, 0),
                "range_min": self.range_min[sid],
                "range_max": self.range_max[sid],
            }
        CAL_PATH.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
        self.status_msg = f"Saved {CAL_PATH.name} in characterization/arm"

    def center_all(self) -> None:
        for sl in self.sliders:
            sl.value = 2048
        self.dirty = True
        self.status_msg = "Centered all sliders to 2048"

    def send_goals_if_needed(self, force: bool = False) -> None:
        if not self.bus or not self.torque_on or self.setup_mode:
            return
        now = time.monotonic()
        if not force and (not self.dirty or (now - self.last_tx_time) < 0.025):
            return
        goals = [(sl.sid, sl.value) for sl in self.sliders]
        self.bus.sync_write_goals(goals, speed=self.speed_slider.value, accel=50)
        self.dirty = False
        self.last_tx_time = now

    def handle_button(self, key: str) -> None:
        if key == "connect":
            if self.bus is None:
                self.connect()
            else:
                self.disconnect()
        elif key == "ping":
            if self.bus is None:
                self.connect()
            else:
                self.scan_and_sync()
        elif key == "torque":
            self.set_torque(not self.torque_on)
        elif key == "center":
            self.center_all()
            self.send_goals_if_needed(force=True)
        elif key == "sync":
            if self.bus:
                self.poll_status(sync_sliders=True)
                self.status_msg = "Synced sliders from servo positions"
        elif key == "setup_tab":
            self.setup_mode = not self.setup_mode
            if self.setup_mode and self.torque_on:
                self.set_torque(False)
        elif key == "scan_any":
            self.scan_any_bus()
        elif key == "src_dec":
            self.source_id = max(0, self.source_id - 1)
        elif key == "src_inc":
            self.source_id = min(252, self.source_id + 1)
        elif key == "rec_limits":
            if not self.recording_limits and self.torque_on:
                self.set_torque(False)
            self.recording_limits = not self.recording_limits
            if self.recording_limits:
                for sid, _ in SO101_JOINTS:
                    st = self.statuses.get(sid)
                    if st is not None:
                        self.range_min[sid] = st.position
                        self.range_max[sid] = st.position
                    else:
                        self.range_min[sid] = 0
                        self.range_max[sid] = TICKS - 1
                self.status_msg = "Recording min/max: move each joint through full physical travel"
            else:
                self.status_msg = "Stopped recording min/max"
        elif key == "reset_limits":
            for sid, _ in SO101_JOINTS:
                self.range_min[sid] = 0
                self.range_max[sid] = TICKS - 1
            self.status_msg = "Reset recorded limits to 0..4095"
        elif key == "zero_all":
            self.zero_all_online()
        elif key == "save_json":
            self.save_calibration_json()
        elif ":" in key:
            action, raw_sid = key.split(":", 1)
            sid = int(raw_sid)
            if action == "set_id":
                self.assign_servo_id(sid)
            elif action == "zero":
                self.zero_servo_here(sid)
            elif action == "dir":
                self.drive_modes[sid] = 0 if self.drive_modes[sid] else 1
                self.status_msg = f"ID {sid} drive_mode={self.drive_modes[sid]}"
            elif action == "lim":
                self.write_eeprom_limits(sid)

    def _draw_button(self, screen: pygame.Surface, btn: Button, font_sm: pygame.font.Font,
                     mouse_pos: tuple[int, int], active_color: tuple[int, int, int] = BTN_ON) -> None:
        hovered = btn.rect.collidepoint(mouse_pos)
        color = active_color if btn.active else (BTN_HOVER if hovered else BTN_BG)
        pygame.draw.rect(screen, color, btn.rect, border_radius=6)
        pygame.draw.rect(screen, (85, 92, 108), btn.rect, width=1, border_radius=6)
        lbl = font_sm.render(btn.label, True, TEXT)
        screen.blit(lbl, lbl.get_rect(center=btn.rect.center))

    def run(self) -> None:
        pygame.init()
        pygame.display.set_caption("SO-101 ST3215 Servo Bridge & Setup")
        screen = pygame.display.set_mode((980, 680))
        if sys.platform == "win32":
            try:
                import ctypes
                hwnd = pygame.display.get_wm_info().get("window")
                if hwnd:
                    ctypes.windll.user32.ShowWindow(hwnd, 1)  # SW_SHOWNORMAL
                    ctypes.windll.user32.SetForegroundWindow(hwnd)
            except Exception:
                pass
        clock = pygame.time.Clock()
        font_lg = pygame.font.SysFont("segoeui", 20, bold=True)
        font = pygame.font.SysFont("consolas", 15)
        font_sm = pygame.font.SysFont("consolas", 13)

        if find_esp_port():
            self.connect()

        running = True
        while running:
            mouse_pos = pygame.mouse.get_pos()
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                    active_btns = list(self.top_buttons)
                    if self.setup_mode:
                        active_btns.extend(self.setup_buttons)
                        active_btns.extend(self.row_buttons)
                    hit_btn = False
                    for btn in active_btns:
                        if btn.rect.collidepoint(event.pos):
                            self.handle_button(btn.key)
                            hit_btn = True
                            break
                    if not hit_btn and not self.setup_mode:
                        all_sliders = [*self.sliders, self.speed_slider]
                        for idx, sl in enumerate(all_sliders):
                            if sl.rect.inflate(16, 20).collidepoint(event.pos):
                                sl.dragging = True
                                self.active_slider_idx = idx
                                if sl.set_from_x(event.pos[0]) and sl.sid > 0:
                                    self.dirty = True
                                break
                elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                    for sl in [*self.sliders, self.speed_slider]:
                        sl.dragging = False
                elif event.type == pygame.MOUSEMOTION and not self.setup_mode:
                    for sl in [*self.sliders, self.speed_slider]:
                        if sl.dragging and sl.set_from_x(event.pos[0]) and sl.sid > 0:
                            self.dirty = True
                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_TAB:
                        self.handle_button("setup_tab")
                    elif event.key == pygame.K_SPACE:
                        self.set_torque(not self.torque_on)
                    elif not self.setup_mode:
                        mods = pygame.key.get_mods()
                        step = 1 if (mods & pygame.KMOD_SHIFT) else 15
                        if event.key == pygame.K_UP:
                            self.active_slider_idx = (self.active_slider_idx - 1) % len(self.sliders)
                        elif event.key == pygame.K_DOWN:
                            self.active_slider_idx = (self.active_slider_idx + 1) % len(self.sliders)
                        elif event.key == pygame.K_LEFT:
                            sl = self.sliders[self.active_slider_idx]
                            sl.value = max(sl.vmin, sl.value - step)
                            self.dirty = True
                        elif event.key == pygame.K_RIGHT:
                            sl = self.sliders[self.active_slider_idx]
                            sl.value = min(sl.vmax, sl.value + step)
                            self.dirty = True

            self.send_goals_if_needed()

            now = time.monotonic()
            poll_interval = 0.08 if self.recording_limits else 0.16
            if self.bus and self.online_ids and (now - self.last_poll_time) >= poll_interval:
                self.poll_status(sync_sliders=False)
                self.last_poll_time = now

            # Dynamic button states
            self.top_buttons[0].label = "Disconnect" if self.bus else f"Connect ({self.port_name})"
            self.top_buttons[0].active = self.bus is not None
            self.top_buttons[2].label = "Torque: ON" if self.torque_on else "Torque: OFF"
            self.top_buttons[2].active = self.torque_on
            self.top_buttons[5].label = "Control Mode" if self.setup_mode else "Setup / Cal"
            self.top_buttons[5].active = self.setup_mode

            self.setup_buttons[3].label = "Rec Min/Max: ON" if self.recording_limits else "Rec Min/Max: OFF"
            self.setup_buttons[3].active = self.recording_limits

            for btn in self.row_buttons:
                if btn.key.startswith("dir:"):
                    sid = int(btn.key.split(":")[1])
                    btn.label = "Dir: -1" if self.drive_modes[sid] else "Dir: +1"
                    btn.active = bool(self.drive_modes[sid])

            # Render
            screen.fill(BG)
            title = font_lg.render("SO-101 ST3215 Controller (ESP8266 USB Bridge)", True, TEXT)
            screen.blit(title, (24, 14))

            port_txt = f"Port: {self.port_name}  |  TX: {self.bus.n_tx if self.bus else 0}  RX: {self.bus.n_rx if self.bus else 0}"
            screen.blit(font_sm.render(port_txt, True, MUTED), (560, 20))

            for idx, btn in enumerate(self.top_buttons):
                self._draw_button(screen, btn, font_sm, mouse_pos, BTN_SETUP if idx == 5 else BTN_ON)

            if self.setup_mode:
                for btn in self.setup_buttons:
                    self._draw_button(screen, btn, font_sm, mouse_pos, BTN_ON)
                src_box = pygame.Rect(232, 100, 90, 32)
                pygame.draw.rect(screen, PANEL, src_box, border_radius=6)
                pygame.draw.rect(screen, (85, 92, 108), src_box, width=1, border_radius=6)
                src_lbl = font_sm.render(f"Src ID: {self.source_id}", True, TEXT)
                screen.blit(src_lbl, src_lbl.get_rect(center=src_box.center))

            # Draw 6 joint rows
            for i, sl in enumerate(self.sliders):
                row_y = 140 + i * 70
                row_rect = pygame.Rect(20, row_y, 940, 60)
                pygame.draw.rect(screen, PANEL, row_rect, border_radius=8)
                if not self.setup_mode and i == self.active_slider_idx:
                    pygame.draw.rect(screen, (72, 82, 105), row_rect, width=1, border_radius=8)

                is_online = sl.sid in self.online_ids
                pygame.draw.circle(screen, OK_GREEN if is_online else (90, 96, 110), (38, row_y + 30), 6)
                screen.blit(font.render(sl.label, True, TEXT), (54, row_y + 20))

                st = self.statuses.get(sl.sid)
                if self.setup_mode:
                    pos_txt = f"pos:{st.position:4d}" if st else "offline"
                    ofs_txt = f"ofs:{self.eeprom_offsets.get(sl.sid, 0):+5d}"
                    lim_txt = f"[{self.range_min[sl.sid]:4d}..{self.range_max[sl.sid]:4d}]"
                    screen.blit(font_sm.render(f"{pos_txt}  {ofs_txt}", True, MEASURED_MARK if st else MUTED), (242, row_y + 12))
                    screen.blit(font_sm.render(f"limits {lim_txt}", True, WARN_AMBER if self.recording_limits else MUTED), (242, row_y + 32))
                else:
                    deg = ticks_to_deg(sl.value)
                    screen.blit(font.render(f"{sl.value:4d} ({deg:+6.1f} deg)", True, TEXT), (742, row_y + 12))
                    if st is not None:
                        sub = f"pos:{st.position:4d}  {st.volts:4.1f}V  {st.temp_c:2d}C"
                        sub_col = ERR_RED if st.temp_c >= 65 else MEASURED_MARK
                    else:
                        sub = "no reply" if self.bus else "offline"
                        sub_col = MUTED
                    screen.blit(font_sm.render(sub, True, sub_col), (742, row_y + 34))

                    pygame.draw.rect(screen, TRACK, sl.rect, border_radius=6)
                    cx = sl.rect.x + int(0.5 * sl.rect.w)
                    pygame.draw.line(screen, (95, 102, 118), (cx, sl.rect.y - 4), (cx, sl.rect.bottom + 4), 1)
                    fill_w = int(sl.norm(sl.value) * sl.rect.w)
                    if fill_w > 0:
                        pygame.draw.rect(
                            screen,
                            TRACK_FILL if self.torque_on else (78, 92, 118),
                            pygame.Rect(sl.rect.x, sl.rect.y, fill_w, sl.rect.h),
                            border_radius=6,
                        )
                    if st is not None:
                        mx = sl.rect.x + int(sl.norm(st.position) * sl.rect.w)
                        pygame.draw.line(screen, MEASURED_MARK, (mx, sl.rect.y - 5), (mx, sl.rect.bottom + 5), 3)
                    tx = sl.rect.x + int(sl.norm(sl.value) * sl.rect.w)
                    pygame.draw.circle(screen, THUMB_ACTIVE if sl.dragging else THUMB, (tx, sl.rect.centery), 11)

            if self.setup_mode:
                for btn in self.row_buttons:
                    self._draw_button(screen, btn, font_sm, mouse_pos, BTN_SETUP)
                if self.found_any_ids:
                    found_lbl = font_sm.render(f"Last bus scan IDs: {self.found_any_ids}", True, OK_GREEN)
                    screen.blit(found_lbl, (24, 574))
                hint = "ID Setup: plug ONE servo, Scan Bus (0-252), click Set ID->N. Zeroing: pose arm at zero, click Zero All."
            else:
                sp = self.speed_slider
                sp_row = pygame.Rect(20, sp.rect.y - 16, 940, 48)
                pygame.draw.rect(screen, PANEL, sp_row, border_radius=8)
                screen.blit(font.render(sp.label, True, MUTED), (40, sp.rect.y - 2))
                pygame.draw.rect(screen, TRACK, sp.rect, border_radius=6)
                sp_w = int(sp.norm(sp.value) * sp.rect.w)
                if sp_w > 0:
                    pygame.draw.rect(screen, (110, 145, 200), pygame.Rect(sp.rect.x, sp.rect.y, sp_w, sp.rect.h), border_radius=6)
                spx = sp.rect.x + int(sp.norm(sp.value) * sp.rect.w)
                pygame.draw.circle(screen, THUMB, (spx, sp.rect.centery), 9)
                sp_txt = "MAX (0)" if sp.value == 0 else f"{sp.value} ticks/s"
                screen.blit(font.render(sp_txt, True, TEXT), (742, sp.rect.y - 2))
                hint = "Tab: Setup/Cal  |  Space: torque  |  Arrows: nudge (Shift=fine)  |  Wiring: D4->DATA, GND->GND"

            screen.blit(font_sm.render(self.status_msg, True, WARN_AMBER if not self.online_ids else OK_GREEN), (24, 626))
            screen.blit(font_sm.render(hint, True, MUTED), (24, 648))

            pygame.display.flip()
            clock.tick(60)

        self.disconnect()
        pygame.quit()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="6-slider GUI & setup for SO-101 ST3215 servos via ESP8266 bridge.")
    parser.add_argument("--port", default=None, help="Serial port (default: auto-detect CP210x / COM14)")
    args = parser.parse_args(argv)
    ArmGui(port_name=args.port).run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
