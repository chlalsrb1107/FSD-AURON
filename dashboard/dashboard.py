"""AURON desktop monitor. Install pyserial to connect to a Bluetooth COM port."""

import argparse
import math
import sys
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk
from typing import NamedTuple

try:
    import serial
except ImportError:
    sys.path.insert(0, str(Path(__file__).with_name(".deps")))
    import serial
from serial.tools import list_ports

from drive_scene import (DriveScene, LANE_COUNT, LANE_WIDTH, LATERAL_LIMIT_MM, PLAYER_CENTRE,
                         ROAD_EDGE, TRAFFIC_STYLES, Traffic, read_cutout, road_position,
                         steering_goal, swept_collision)
from filming import FilmingRun

BG = "#090e15"
PANEL = "#111a25"
BORDER = "#263547"
TEXT = "#edf4fa"
MUTED = "#a2b4c5"
TEAL = "#65e8cc"
RED = "#ff7779"
FONT = "Segoe UI"
CONTROL_INTERVAL = .12
TELEMETRY_CONTROL_TIMEOUT = .40
STEERING_TIMEOUT = .70
# The board reports current and target positions in half-steps (KIT_RPM_STEPS).
RPM_NEEDLE_MAX_STEPS = 1600
RH_STATUS = ("waiting", "", "E3 LOW", "no response", "timing error", "invalid frame")


class SteeringFrame(NamedTuple):
    flags: int
    position: int
    center: int
    model: int
    motor_id: int
    baud: int
    protocol: int
    error: int


def parse_steering(line):
    fields = line.split(b",")
    if len(fields) != 9 or fields[0] != b"MX":
        return None
    try:
        frame = SteeringFrame(*map(int, fields[1:]))
    except ValueError:
        return None
    if not (0 <= frame.flags <= 31 and 0 <= frame.position <= 4095 and
            0 <= frame.center <= 4095 and frame.model in (0, 29, 30) and
            0 <= frame.motor_id <= 253 and 0 <= frame.baud <= 3_000_000 and
            0 <= frame.protocol <= 2 and 0 <= frame.error <= 255):
        return None
    return frame


def parse_frame(line):
    fields = line.split(b",")
    if len(fields) != 5 or fields[0] != b"DRV":
        return None
    try:
        speed, lateral, distance, brake = map(int, fields[1:])
    except ValueError:
        return None
    if not (0 <= speed <= 80 and -LATERAL_LIMIT_MM <= lateral <= LATERAL_LIMIT_MM and
            0 <= distance <= 0xFFFFFFFF and brake in (0, 1)):
        return None
    return speed, lateral, distance, brake


def parse_environment(line):
    fields = line.split(b",")
    if len(fields) != 5 or fields[0] != b"ENV":
        return None
    try:
        flags, humidity, light, distance = map(int, fields[1:])
    except ValueError:
        return None
    if 0 <= flags <= 7 and 0 <= humidity <= 100 and 0 <= light <= 4095 and 0 <= distance <= 400:
        return flags, humidity, light, distance
    return None


class WeatherFrame(NamedTuple):
    flags: int
    humidity: int
    light: int
    range_mm: int
    events: int
    raining: int


def parse_weather(line):
    fields = line.split(b",")
    if len(fields) != 7 or fields[0] != b"WX":
        return None
    try:
        sample = WeatherFrame(*map(int, fields[1:]))
    except ValueError:
        return None
    if (0 <= sample.flags <= 7 and 0 <= sample.humidity <= 100 and
            0 <= sample.light <= 4095 and 0 <= sample.range_mm <= 4000 and
            0 <= sample.events <= 0xffffffff and sample.raining in (0, 1)):
        return sample
    return None


def parse_kit_io(line):
    fields = line.split(b",")
    if len(fields) != 3 or fields[0] != b"IO":
        return None
    try:
        phase, status = map(int, fields[1:])
    except ValueError:
        return None
    if phase in (-1, 0, 1) and 0 <= status < len(RH_STATUS):
        return phase, status
    return None


class CabinFrame(NamedTuple):
    temperature: int | None
    fan: int | None
    wiper: int
    pwm: int


def parse_cabin(line):
    fields = line.split(b",")
    if len(fields) != 5 or fields[0] != b"CAB":
        return None
    try:
        temp, fan, wiper, duty = map(int, fields[1:])
    except ValueError:
        return None
    if (temp != -99 and not -20 <= temp <= 60) or not (-1 <= fan <= 3 and 0 <= wiper <= 2 and 0 <= duty <= 100):
        return None
    return CabinFrame(None if temp == -99 else temp, None if fan < 0 else fan, wiper, duty)


def parse_rpm(line):
    fields = line.split(b",")
    if len(fields) != 4 or fields[0] != b"RPM":
        return None
    try:
        rpm, position, target = map(int, fields[1:])
    except ValueError:
        return None
    if 800 <= rpm <= 6000 and 0 <= position <= RPM_NEEDLE_MAX_STEPS and 0 <= target <= RPM_NEEDLE_MAX_STEPS:
        return rpm
    return None


def play_crash_buzzer(root):
    if sys.platform != "win32":
        root.bell()
        return
    import winsound

    def buzz():
        try:
            winsound.Beep(950, 180)
            winsound.Beep(620, 320)
        except RuntimeError:
            winsound.PlaySound("SystemExclamation", winsound.SND_ALIAS | winsound.SND_ASYNC)

    threading.Thread(target=buzz, daemon=True).start()


class Dashboard:
    def __init__(self, root):
        self.root = root
        self.device = None
        self.connection_lock = threading.Lock()
        self.connection_attempt = None
        self.connection_result = None
        self.buffer = bytearray()
        self.last_frame = None
        self.board_state = None
        self.next_control = 0.0
        self.state = (0, 0, 0, 0)
        self.last_render = None
        self.last_road_render = None
        self.last_update = time.monotonic()
        self.demo_since = None
        self.scene = None
        self.fallback = None
        self.traffic_sprites = {}
        self.scaled_traffic_sprites = {}
        self.traffic = Traffic()
        self.player_x = PLAYER_CENTRE
        self.crashed = False
        self.live_run_started = False
        self.steering_frame = None
        self.steering_at = 0.0
        self.auto_lane = None
        self.reset_drive_inputs()
        self.center_pending = False
        self.right_pending = False
        self.calibration_until = 0.0
        self.port = tk.StringVar()
        self.status = tk.StringVar(value="Select a Bluetooth port")
        root.configure(bg=BG)
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure("Aurora.TButton", background="#1c2b3a", foreground=TEXT,
                        bordercolor=BORDER, padding=(11, 7), font=(FONT, 10))
        style.map("Aurora.TButton", background=[("active", "#304559")])
        style.configure("Connect.TButton", background=TEAL, foreground=BG,
                        bordercolor=TEAL, padding=(12, 7), font=(FONT, 10, "bold"))
        style.map("Connect.TButton", background=[("active", "#a1f7e5")])
        style.configure("Port.TCombobox", fieldbackground=PANEL, foreground=TEXT,
                        background="#1c2b3a", arrowcolor=TEXT, padding=5)
        style.map("Port.TCombobox", fieldbackground=[("readonly", PANEL)],
                  foreground=[("readonly", TEXT)])
        root.option_add("*TCombobox*Listbox.background", PANEL)
        root.option_add("*TCombobox*Listbox.foreground", TEXT)

        header = tk.Frame(root, bg=PANEL, padx=22, pady=12)
        header.pack(fill="x")
        tk.Label(header, text="A U R O N", bg=PANEL, fg=TEXT,
                 font=(FONT, 20, "bold")).pack(side="left")
        self.connection = tk.Frame(header, bg=PANEL)
        self.connection.pack(side="right")
        self.ports = ttk.Combobox(self.connection, textvariable=self.port, width=8,
                                  state="readonly", style="Port.TCombobox")
        self.ports.pack(side="left", padx=(0, 6))
        for label, command, button_style in (
            ("Demo", self.toggle_demo, "Aurora.TButton"),
            ("Refresh", self.refresh, "Aurora.TButton"),
            ("Connect", self.connect, "Connect.TButton"),
            ("Disconnect", self.disconnect, "Aurora.TButton"),
        ):
            ttk.Button(self.connection, text=label, command=command,
                       style=button_style).pack(side="left", padx=3)
        self.film_button = ttk.Button(self.connection, text="촬영 데모", command=self.start_filming,
                                      style="Aurora.TButton")
        self.film_button.pack(side="left", padx=3)
        footer = tk.Frame(root, bg=PANEL, padx=22, pady=8)
        footer.pack(side="bottom", fill="x")
        tk.Label(footer, textvariable=self.status, bg=PANEL, fg=MUTED,
                 font=(FONT, 10)).pack(side="left")
        self.lcd_button = ttk.Button(footer, text="LCD 재초기화", style="Aurora.TButton",
                                     command=self.restart_lcd)
        self.lcd_button.pack(side="right")
        self.lcd_button.state(["disabled"])
        body = tk.Frame(root, bg=BG, padx=18, pady=14)
        body.pack(fill="both", expand=True)
        body.columnconfigure(1, weight=1)
        body.rowconfigure(0, weight=1)
        self.instruments = tk.Canvas(body, width=205, background=PANEL, highlightthickness=0)
        self.instruments.grid(row=0, column=0, sticky="ns", padx=(0, 12))
        frame = tk.Frame(body, bg=BORDER, padx=1, pady=1)
        frame.grid(row=0, column=1, sticky="nsew")
        strip = tk.Frame(frame, bg=PANEL, padx=14, pady=7)
        strip.pack(fill="x")
        tk.Label(strip, text="DRIVING VIEW", bg=PANEL, fg=TEXT,
                 font=(FONT, 10, "bold")).pack(side="left")
        self.view_status = tk.Label(strip, text="NO LIVE DATA", bg=PANEL, fg=MUTED,
                                    font=(FONT, 9, "bold"))
        self.view_status.pack(side="right")
        self.sensor_note = tk.StringVar()
        tk.Label(strip, textvariable=self.sensor_note, bg=PANEL, fg=MUTED,
                 font=(FONT, 9)).pack(side="left", padx=14)
        self.steering_note = tk.StringVar(value="MX-28AT · offline")
        steering_bar = tk.Frame(frame, bg=PANEL, padx=12, pady=4)
        steering_bar.pack(fill="x")
        tk.Label(steering_bar, textvariable=self.steering_note, bg=PANEL, fg=MUTED,
                 font=(FONT, 9)).pack(side="left")
        self.steering_buttons = {}
        for label, callback in (("Mode", self.toggle_mode),
                                ("Set Right", self.set_right), ("Set Center", self.set_center)):
            button = ttk.Button(steering_bar, text=label, command=callback, style="Aurora.TButton")
            button.pack(side="right", padx=3)
            button.state(["disabled"])
            self.steering_buttons[label] = button
        self.viewport = tk.Frame(frame, bg="#334252")
        self.viewport.pack(fill="both", expand=True)
        sprite = Path(__file__).with_name("auron_sedan.png")
        self.car_sprite = tk.PhotoImage(master=root, file=str(sprite)) if sprite.exists() else None
        self.refresh()
        root.bind("<F5>", lambda event: self.start_filming() if self.filming else None)
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.update_timer = root.after(24, self.update)

    def reset_drive_inputs(self):
        self.filming = None
        self.impact_speed = None
        self.environment_at = 0.
        self.range_mm = self.humidity = self.near_events = None
        self.rain = self.dark = self.obstacle_near = False
        self.lead_brake_pending = False
        self.hazard_until = 0.
        self.lateral_rate = self.demo_wheel = 0.
        self.demo_speed = self.demo_lateral = 0.
        self.auto_speed = None
        self.io_at = self.dry_humidity = None
        self.signal_phase = self.rh_status = self.planned_turn = 0
        self.turn_at = 0.
        self.cabin = self.rpm = None
        self.cabin_at = self.rpm_at = 0.

    def refresh(self):
        ports = [port.device for port in list_ports.comports()]
        self.ports["values"] = ports
        if self.port.get() not in ports:
            self.port.set("COM15" if "COM15" in ports else ports[0] if len(ports) == 1 else "")

    def connect(self):
        if not self.port.get():
            self.status.set("Select the HC-06 outgoing COM port, then Connect")
            return
        self.demo_since = None
        self.disconnect()
        port = self.port.get()
        attempt = object()
        with self.connection_lock:
            self.connection_attempt = attempt
        self.status.set(f"Connecting to {port}…")
        threading.Thread(target=self.open_serial, args=(port, attempt), daemon=True).start()

    def open_serial(self, port, attempt):
        device = error = None
        try:
            device = serial.Serial(port, baudrate=9600, timeout=0, write_timeout=0)
        except (OSError, ValueError) as exc:
            error = str(exc)
        with self.connection_lock:
            if self.connection_attempt is attempt:
                self.connection_result = (port, device, error)
                return
        if device is not None:
            device.close()

    def finish_connection(self):
        with self.connection_lock:
            result, self.connection_result = self.connection_result, None
            if result is not None:
                self.connection_attempt = None
        if result is None:
            return
        port, self.device, error = result
        if error is not None:
            self.status.set(f"Could not connect to {port} · {error}")
            return
        self.board_state = "arming"
        self.status.set("Connected · release accelerator to arm")

    def disconnect(self):
        with self.connection_lock:
            self.connection_attempt = None
            pending, self.connection_result = self.connection_result, None
        if pending is not None and pending[1] is not None:
            pending[1].close()
        if self.device is not None:
            self.send_board(b"STOP")
            self.close_serial()
        self.device = None
        self.last_frame = None
        self.board_state = None
        self.next_control = 0.0
        self.demo_since = None
        self.state = (0, 0, 0, 0)
        self.buffer.clear()
        self.traffic = Traffic()
        self.player_x = PLAYER_CENTRE
        self.crashed = False
        self.live_run_started = False
        self.steering_frame = None
        self.steering_at = 0.0
        self.auto_lane = None
        self.center_pending = self.right_pending = False
        self.reset_drive_inputs()
        self.calibration_until = 0.0
        if self.scene is not None:
            self.scene.reset_motion()
        self.status.set("Disconnected")

    def close(self):
        self.root.after_cancel(self.update_timer)
        self.disconnect()
        if self.scene is not None:
            self.scene.close()
        self.root.destroy()

    def toggle_demo(self):
        if self.demo_since is not None and not self.crashed:
            self.disconnect()
            return
        self.disconnect()
        self.demo_since = time.monotonic()
        self.status.set("Demo · simulated telemetry")

    def start_filming(self):
        if self.device is not None or self.connection_attempt is not None:
            return
        self.disconnect()
        self.filming = FilmingRun()
        self.traffic = self.filming.traffic
        self.demo_since = self.last_update = time.monotonic()
        self.status.set("촬영 데모 · 모의 입력 | 수동 주행")

    def restart_lcd(self):
        if self.device is not None and self.board_state == "ready" and self.cabin is not None:
            self.send_board(b"LCDINIT")

    def steering_connected(self, now):
        return (self.device is not None and self.board_state == "ready" and not self.crashed and
                self.steering_frame is not None and now - self.steering_at < STEERING_TIMEOUT)

    def set_center(self):
        now = time.monotonic()
        if (now >= self.calibration_until and self.steering_connected(now) and self.state[0] == 0 and
                self.auto_lane is None and self.steering_frame.flags & 9 == 9):
            self.center_pending, self.right_pending = True, False
            self.calibration_until = now + .35
            self.next_control = 0.0

    def set_right(self):
        now = time.monotonic()
        if (now >= self.calibration_until and self.steering_connected(now) and self.state[0] == 0 and
                self.auto_lane is None and self.steering_frame.flags & 27 == 11):
            self.right_pending = True
            self.calibration_until = now + .35
            self.next_control = 0.0

    def enable_auto(self):
        now = time.monotonic()
        demo = self.demo_since is not None and not self.crashed
        if demo or (now >= self.calibration_until and self.steering_connected(now) and
                    self.state[0] == 0 and not self.state[3] and
                    self.steering_frame.flags & 27 == 27 and not self.steering_frame.error):
            x = road_position(self.state[1])
            self.auto_lane = min(self.traffic.lanes, key=lambda lane: abs(lane.x - x)).x
            self.demo_speed, self.demo_lateral = self.state[:2]
            self.auto_speed = 0
            self.next_control = 0.0

    def toggle_mode(self):
        if self.auto_lane is not None:
            self.enable_manual()
        else:
            self.enable_auto()

    def enable_manual(self):
        self.auto_lane = self.auto_speed = None
        self.next_control = 0.0
        if self.device is not None:
            self.send_board(b"MANUAL")

    def update_steering_panel(self, now):
        online = self.steering_connected(now)
        frame = self.steering_frame if online else None
        flags = frame.flags if frame else 0
        stopped = self.state[0] == 0
        manual = flags & 9 == 9 and self.auto_lane is None and now >= self.calibration_until
        available = {"Set Center": manual and stopped, "Set Right": manual and stopped and flags & 18 == 2,
                     "Mode": (self.demo_since is not None and not self.crashed) or self.auto_lane is not None or
                     (manual and stopped and not self.state[3] and flags & 18 == 18 and not frame.error)}
        if self.filming:
            available["Mode"] = False
        self.film_button.state(["disabled" if self.device is not None or self.connection_attempt is not None else "!disabled"])
        lcd_ready = self.board_state == "ready" and self.cabin is not None and now-self.cabin_at < 1.6
        self.lcd_button.state(["!disabled" if lcd_ready else "disabled"])
        self.steering_buttons["Mode"].configure(text="Mode · Auto" if self.auto_lane is not None else "Mode · Manual")
        for text, button in self.steering_buttons.items():
            button.state(["!disabled" if available[text] else "disabled"])
        if self.demo_since is not None:
            message = "simulated"
        elif not frame:
            message = "offline"
        elif not frame.model:
            message = "searching"
        elif frame.error:
            message = f"fault {frame.error} · {'torque off' if flags & 8 else 'torque unverified'}"
        elif flags & 4:
            message = f"AUTO · position {frame.position}"
        elif self.auto_lane is not None:
            message = "AUTO · checking motor"
        elif not flags & 8:
            message = "checking torque off"
        elif not flags & 2:
            message = "center the wheel, then Set Center"
        elif not flags & 16:
            message = "turn right, then Set Right"
        else:
            message = f"MANUAL · position {frame.position}"
        self.steering_note.set(f"MX-28AT · {message}")

    @staticmethod
    def demo_frame(elapsed):
        # The demonstration generates the same units as the board's DRV frame.
        cycle = elapsed % 24.0
        brake = 18.0 <= cycle < 21.0
        speed = min(65, 13 * elapsed)
        speed *= 1.0 - .68 * max(0.0, min(1.0, 1.0 - abs(cycle - 19.5) / 1.5))
        return round(speed), round(LATERAL_LIMIT_MM * math.sin(elapsed * .28)), brake

    def apply_environment(self, flags, humidity, light, mm, now, events=None, raining=None):
        self.environment_at = now
        self.humidity = humidity if flags & 1 else None
        self.range_mm = mm if flags & 4 and 20 <= mm <= 4000 else None
        self.dark = bool(flags & 2) and light <= (1450 if self.dark else 1200)
        if self.humidity is None:
            self.rain, self.dry_humidity = False, None
        elif raining is not None:
            self.rain = bool(raining)
        else:
            if self.dry_humidity is None:
                self.dry_humidity = humidity
            onset = min(60, round(self.dry_humidity) + 6)
            self.rain = humidity > onset-4 if self.rain else humidity >= onset
            if not self.rain:
                self.dry_humidity += (humidity-self.dry_humidity)/128.
        close = self.range_mm is not None and self.range_mm < 50
        if events is not None and self.near_events is not None:
            triggered = 0 < (events-self.near_events) % (1 << 32) < (1 << 31)
        else:
            triggered = close and not self.obstacle_near
        if events is not None:
            self.near_events = events
        if close:
            self.obstacle_near = True
        elif self.range_mm is None or self.range_mm >= 65:
            self.obstacle_near = False
        self.lead_brake_pending |= triggered

    def service_hazard(self, now, *, simulated=False):
        if not self.lead_brake_pending:
            return
        self.lead_brake_pending = False
        if (not self.crashed and self.state[0] > 0 and (simulated or self.board_state == "ready")
                and now - self.environment_at < 3):
            self.traffic.brake_lead(road_position(self.state[1]), self.state[0])
            self.hazard_until = now + 3

    def plan_auto(self, now):
        speed, lateral = self.state[:2]
        x = road_position(lateral)
        self.auto_lane, self.auto_speed = self.traffic.plan(
            x, self.auto_lane, speed, lateral_rate=self.lateral_rate)
        goal = steering_goal(self.auto_lane, lateral, self.lateral_rate, speed)
        offset = self.auto_lane - x
        turn = -1 if offset < -.28 else 1 if offset > .28 else 0
        if turn != self.planned_turn:
            self.planned_turn, self.turn_at = turn, now
        return goal, turn

    def vehicle_signal(self, now, live, demo):
        if self.crashed:
            return 0
        if live and self.io_at is not None:
            return self.signal_phase if now-self.io_at < .9 else 0
        if demo and self.filming and self.auto_lane is None:
            return self.filming.manual_signal()
        # Older boards and the demo have no physical LED phase to mirror.
        if (demo or live) and self.auto_lane is not None and (now-self.turn_at) % .54 < .36:
            return self.planned_turn
        return 0

    def advance_demo(self, now, dt):
        if self.auto_lane is None:
            speed, lateral, brake = self.demo_frame(now - self.demo_since)
        else:
            goal, _ = self.plan_auto(now)
            self.demo_wheel += (goal - self.demo_wheel) * min(1., dt / .18)
            change = self.auto_speed - self.demo_speed
            self.demo_speed += max(-25.2 * dt, min(10.8 * dt, change))
            self.lateral_rate = self.demo_speed / 3.6 * self.demo_wheel / 10.
            self.demo_lateral = max(-LATERAL_LIMIT_MM, min(LATERAL_LIMIT_MM,
                                    self.demo_lateral + self.lateral_rate * dt))
            speed, lateral, brake = round(self.demo_speed), round(self.demo_lateral), False
        self.state = speed, lateral, self.state[2] + round(speed * dt * 1000 / 3.6), brake

    def read_frames(self):
        try:
            self.buffer.extend(self.device.read(512))
        except OSError as error:
            self.serial_failed(error)
            return
        while b"\n" in self.buffer:
            line, _, remainder = self.buffer.partition(b"\n")
            self.buffer = bytearray(remainder)
            line = line.strip()
            if line == b"CTRL,READY" and not self.crashed and self.board_state == "arming":
                self.board_state = "ready"
                self.state = (0, 0, 0, 0)
                self.player_x, self.lateral_rate = PLAYER_CENTRE, 0.
                self.live_run_started = False
                self.next_control = 0.0
            elif line == b"CTRL,STOPPED" and self.crashed:
                self.board_state = "stopped"
                self.status.set("Collision · board confirmed motor output off. Connect to restart.")
            elif line == b"CTRL,LINK_LOST" and not self.crashed and self.board_state == "ready":
                self.board_state = "lost"
                self.auto_lane = self.auto_speed = None
                self.lead_brake_pending = False
            steering = parse_steering(line)
            if steering is not None:
                self.steering_frame = steering
                self.steering_at = time.monotonic()
            now = time.monotonic()
            cabin = parse_cabin(line)
            if cabin is not None:
                self.cabin, self.cabin_at = cabin, now
            rpm = parse_rpm(line)
            if rpm is not None:
                self.rpm, self.rpm_at = rpm, now
            kit_io = parse_kit_io(line)
            if kit_io is not None:
                self.signal_phase, self.rh_status = kit_io
                self.io_at = now
            weather = parse_weather(line)
            if weather is not None:
                self.apply_environment(*weather[:4], now, weather.events, weather.raining)
            elif self.near_events is None:
                environment = parse_environment(line)
                if environment is not None:
                    flags, humidity, light, cm = environment
                    self.apply_environment(flags, humidity, light, cm * 10, now)
            frame = parse_frame(line)
            if frame is not None:
                # A DRV already in flight before READY belongs to the previous run.
                # Its timestamp is still needed for the RESET handshake.
                if self.board_state == "ready" and not self.crashed:
                    if self.last_frame is not None:
                        interval = now - self.last_frame
                        if .04 <= interval <= TELEMETRY_CONTROL_TIMEOUT:
                            rate = (frame[1] - self.state[1]) / interval
                            self.lateral_rate = .55*self.lateral_rate + .45*max(-3000., min(3000., rate))
                    self.state = frame
                self.last_frame = now
        if len(self.buffer) > 256:
            self.buffer.clear()

    def close_serial(self):
        device, self.device = self.device, None
        if device is not None:
            try:
                device.close()
            except (serial.SerialException, OSError):
                pass

    def serial_failed(self, error):
        self.close_serial()
        self.last_frame = None
        self.board_state = "lost"
        self.auto_lane = self.auto_speed = None
        self.reset_drive_inputs()
        if self.crashed:
            self.status.set("Collision · board response unavailable. Control heartbeat stopped.")
        else:
            self.status.set(f"Bluetooth link lost · {error}")

    def send_board(self, command):
        if self.device is None:
            return
        try:
            # The leading delimiter recovers from an interrupted previous write.
            self.device.write(b"\n" + command + b"\n")
        except serial.SerialTimeoutException:
            pass  # The next periodic send retries, or the board stops on timeout.
        except (serial.SerialException, OSError) as error:
            self.serial_failed(error)

    def service_board(self, now):
        if self.device is None or now < self.next_control:
            return
        self.next_control = now + CONTROL_INTERVAL
        if self.crashed:
            if self.board_state != "stopped":
                self.send_board(b"CRASH")
            return
        fresh = self.last_frame is not None and now - self.last_frame < TELEMETRY_CONTROL_TIMEOUT
        if self.board_state == "ready" and not fresh:
            self.board_state = "lost"
            self.auto_lane = self.auto_speed = None
            self.send_board(b"STOP")
        elif fresh and self.board_state == "arming":
            self.send_board(b"RESET")
        elif fresh and self.board_state == "ready":
            if self.auto_lane is not None and (not self.steering_connected(now) or self.state[3] or
                                               self.steering_frame.error):
                self.auto_lane = self.auto_speed = None
            if self.auto_lane is not None:
                goal, turn = self.plan_auto(now)
                self.send_board(f"RUN\nAUTO,{goal},{self.auto_speed},{turn}".encode("ascii"))
            elif self.center_pending:
                self.center_pending = False
                self.send_board(b"RUN\nCENTER")
            elif self.right_pending:
                self.right_pending = False
                self.send_board(b"RUN\nRIGHT")
            else:
                self.send_board(b"RUN\nMANUAL")

    def advance_traffic(self, live, demo, dt):
        speed, lateral, distance, _ = self.state
        ready = live and self.board_state == "ready"
        if ready and speed > 0:
            self.live_run_started = True
        active = (demo or (ready and self.live_run_started)) and not self.crashed
        if not active:
            return
        cars_before = [(car, car.gap) for car in self.traffic.cars]
        self.traffic.advance(speed, dt)
        x = road_position(lateral)
        if any(swept_collision(self.player_x, x, car.x, gap, car.gap) for car, gap in cars_before):
            self.crashed = True
            self.impact_speed = speed
            self.state = 0, lateral, distance, 1
            self.auto_lane = self.auto_speed = None
            if self.filming:
                self.cabin = self.cabin._replace(pwm=0)
                self.rpm = 800
                self.status.set("촬영 데모 · 모의 충돌 | F5를 누르면 처음부터 재생합니다")
            elif self.device is None:
                self.status.set("Collision · run ended. Select Demo to restart.")
            else:
                self.status.set("Collision · waiting for board stop confirmation")
                self.next_control = 0.0
                self.service_board(time.monotonic())
            play_crash_buzzer(self.root)
        self.player_x = x

    def render(self, live, link_waiting, demo, dt):
        width, height = self.viewport.winfo_width(), self.viewport.winfo_height()
        if width < 2 or height < 2:
            return
        speed, lateral, distance, brake = self.state
        brake = brake or (self.auto_speed is not None and self.auto_speed < speed - 1)
        ready = live and self.board_state == "ready"
        active = (demo or (ready and self.live_run_started)) and not self.crashed
        now = time.monotonic()
        environment_live = self.environment_at > 0 and now - self.environment_at < 3
        rain, dark = self.rain and environment_live, self.dark and environment_live
        signal = self.vehicle_signal(now, live, demo)
        if self.scene is None and self.fallback is None:
            try:
                self.scene = DriveScene(self.viewport)
            except OSError:
                self.fallback = tk.Canvas(self.viewport, bg=BG, highlightthickness=0)
                self.fallback.pack(fill="both", expand=True)
                for index, style in enumerate(TRAFFIC_STYLES):
                    try:
                        self.traffic_sprites[index] = read_cutout(self.root, style.filename, style.crop)
                    except tk.TclError:
                        continue
        if self.scene is not None:
            self.scene.render(width, height, lateral, distance, (active or self.crashed) and brake,
                              0 if self.crashed else dt,
                              self.traffic.cars, crashed=self.crashed, dark=dark, rain=rain, signal=signal)
        status = ("COLLISION · RUN ENDED" if self.crashed else "LEAD CAR BRAKING" if now < self.hazard_until else "DEMO" if demo else
                  "LIVE" if active else "READY" if ready else
                  "WAITING FOR BOARD" if link_waiting else "NO LIVE DATA")
        if self.filming:
            status = "촬영 데모" + (" · 충돌 종료" if self.crashed else " · 앞차 급정지" if now < self.hazard_until else " · 모의 입력")
        self.view_status.configure(text=status, fg=RED if self.crashed else TEAL if active else MUTED)
        humidity = f"{self.humidity}%" if environment_live and self.humidity is not None else "—"
        if humidity == "—" and live and self.io_at is not None and now-self.io_at < .9:
            humidity = RH_STATUS[self.rh_status] or "—"
        range_text = f"{self.range_mm/10:.1f} cm" if environment_live and self.range_mm is not None else "—"
        target = f"   ·   AUTO {self.auto_speed} km/h" if self.auto_speed is not None else ""
        self.sensor_note.set(f"RH {humidity}{' · RAIN' if rain else ''}   |   RANGE {range_text}{target}")
        c = self.instruments
        w, h = c.winfo_width(), c.winfo_height()
        cabin = self.cabin if self.filming or (live and now-self.cabin_at < 1.6) else None
        rpm = self.rpm if self.filming or (live and now-self.rpm_at < 1.6) else None
        signature = (width, height, w, h, self.state, live, link_waiting, demo,
                     self.crashed, rain, dark, self.auto_speed, cabin, rpm)
        if signature != self.last_render:
            self.last_render = signature
            c.delete("all")
            self.draw_instruments(c, 0, 0, w, h, speed, lateral, distance, brake,
                                  ready or active or self.crashed, link_waiting, demo)
            rows = [("RPM", f"{rpm:,}" if rpm is not None else "—"),
                    ("WIPER", ("OFF", "LOW", "HIGH")[cabin.wiper] if cabin else "—"),
                    ("CABIN TEMP", f"{cabin.temperature} °C" if cabin and cabin.temperature is not None else "—"),
                    ("A/C FAN", f"{cabin.fan} / 3" if cabin and cabin.fan is not None else "—"),
                    ("WHEEL PWM", f"{cabin.pwm}%" if cabin else "—")]
            for i, (label, value) in enumerate(rows):
                y = 368 + 25*i
                if y+12 <= h:
                    self.text(c, 17, y, label, 9, MUTED, True)
                    self.text(c, w-17, y, value, 11, TEXT, anchor="e")
        road_signature = (signature, signal)
        if self.fallback is not None and (active or rain or road_signature != self.last_road_render):
            self.last_road_render = road_signature
            self.fallback.delete("all")
            self.draw_road(self.fallback, 0, 0, width, height, lateral, distance, brake,
                           active or self.crashed, dark, signal)
            if rain:
                self.draw_canvas_weather(self.fallback, width, height, False, True, now)
            if self.crashed:
                self.fallback.create_rectangle(3, 3, width-3, height-3, outline=RED, width=5)

    @staticmethod
    def text(canvas, x, y, text, size=11, color=TEXT, bold=False, anchor="w"):
        canvas.create_text(x, y, text=text, fill=color, anchor=anchor,
                           font=(FONT, size, "bold" if bold else "normal"))

    def draw_instruments(self, c, x0, y0, x1, y1, speed, lateral, distance, brake, live, waiting, demo):
        c.create_rectangle(x0, y0, x1, y1, fill=PANEL, outline=BORDER)
        left, right = x0 + 17, x1 - 17
        accent = RED if live and brake else TEAL
        self.text(c, left, y0 + 24, "VEHICLE SPEED", 10, MUTED, True)
        self.text(c, left, y0 + 75, f"{speed:02d}" if live else "—", 49, TEXT, True)
        self.text(c, right, y0 + 93, "km/h", 11, MUTED, anchor="e")
        track_y = y0 + 119
        c.create_rectangle(left, track_y, right, track_y + 5, fill=BORDER, outline="")
        if live and speed:
            c.create_rectangle(left, track_y, left + (right-left)*speed/80,
                               track_y + 5, fill=accent, outline="")
        self.text(c, left, track_y + 21, "0", 9, MUTED)
        self.text(c, right, track_y + 21, "80", 9, MUTED, anchor="e")
        c.create_line(left, y0 + 164, right, y0 + 164, fill=BORDER)
        self.text(c, left, y0 + 190, "DRIVE STATE", 10, MUTED, True)
        if self.crashed:
            state = "COLLISION"
        elif self.auto_lane is not None:
            state = "AUTO · BRAKING" if brake else "AUTO"
        elif live:
            state = "BRAKING" if brake else "DEMO" if demo and not self.filming else "MANUAL"
        else:
            state = "WAITING" if waiting else "OFFLINE"
        self.text(c, left, y0 + 219, state, 17, RED if self.crashed else accent if live else MUTED, True)
        if self.crashed and self.impact_speed is not None:
            self.text(c, left, y0 + 243, f"Impact  {self.impact_speed} km/h", 10, RED)
        if y1 - y0 >= 375:
            self.text(c, left, y0 + 269, "LATERAL POSITION", 10, MUTED, True)
            middle = (left + right) / 2
            c.create_line(left, y0 + 293, right, y0 + 293, fill=BORDER, width=3)
            c.create_line(middle, y0 + 286, middle, y0 + 300, fill=MUTED)
            if live:
                mark = middle + road_position(lateral) / ROAD_EDGE * (right-left)/2
                c.create_oval(mark-4, y0+289, mark+4, y0+297, fill=TEAL, outline="")
            self.text(c, left, y0 + 332, "TRIP", 10, MUTED, True)
            self.text(c, right, y0 + 332, f"{distance/1000:,.1f} m" if live else "—", 11,
                      anchor="e")

    def draw_road(self, c, x0, y0, x1, y1, lateral, distance, brake, live, dark=False, signal=0):
        c.create_rectangle(x0, y0, x1, y1, fill="#0e1824", outline=BORDER)
        center, vanishing = (x0 + x1)/2, y0 + (y1-y0)*0.34
        top_width, bottom_width = (x1-x0)*0.018, (x1-x0)*0.44
        for i in range(18):
            shade = 53 + 3*i
            y = y0 + i * (vanishing-y0)/18
            next_y = y0 + (i+1) * (vanishing-y0)/18
            c.create_rectangle(x0+1, y+1, x1-1, next_y+1,
                               fill=f"#{shade:02x}{shade+15:02x}{shade+24:02x}", outline="")
        c.create_rectangle(x0+1, vanishing, x1-1, y1-1, fill="#40484d", outline="")
        self.draw_city(c, x0, y0, x1, y1, center, vanishing,
                       top_width, bottom_width, distance if live else 0)
        c.create_polygon(center-top_width, vanishing, center+top_width, vanishing,
                         center+bottom_width, y1-1, center-bottom_width, y1-1,
                         fill="#2c333a", outline="#a4acaa", width=2)
        for side in (-1, 1):
            c.create_line(center + side * top_width * .94, vanishing,
                          center + side * bottom_width * .94, y1-1,
                          fill="#c8cac6", width=2)
        phase = (distance % 5400) / 5400 if live else 0
        for i in range(14):
            t = (i + phase) / 14
            end = min(t + 0.039, 1)
            y, end_y = (vanishing + t*t*(y1-vanishing),
                        vanishing + end*end*(y1-vanishing))
            width = top_width + (bottom_width-top_width)*t*t
            end_width = top_width + (bottom_width-top_width)*end*end
            for lane in range(1, LANE_COUNT):
                offset = 2 * lane / LANE_COUNT - 1
                c.create_line(center + width*offset, y, center + end_width*offset, end_y,
                              fill="#a5b0b6", width=max(1, int(4*t)))
        y = y1 - 31
        road_width = top_width + (bottom_width-top_width) * (y-vanishing) / (y1-vanishing)
        player_x = center + road_width * road_position(lateral if live else 0) / ROAD_EDGE
        if dark:
            for side in (-1, 1):
                lamp = player_x + side*43
                far = center + (lamp-center)*.46
                far_y = vanishing + (y-vanishing)*.46
                c.create_polygon(lamp-13,y-72, far-45,far_y, far+45,far_y, lamp+13,y-72,
                                 fill="#dbcba0", stipple="gray50", outline="")
        for car in sorted(self.traffic.cars, key=lambda car: car.gap, reverse=True):
            if car.gap <= 0:
                continue
            depth = 8.0 / (8.0 + car.gap)
            y = vanishing + (y1 - 31 - vanishing) * depth
            width = top_width + (bottom_width - top_width) * depth
            x = center + width * car.x / ROAD_EDGE
            half = width * .088
            style = TRAFFIC_STYLES[car.style]
            roof = half * .85 * style.height_scale
            color = '#{:02x}{:02x}{:02x}'.format(*(round(channel * 255) for channel in style.color))
            c.create_oval(x-half*1.1, y-roof*.18, x+half*1.1, y+roof*.13,
                          fill="#171f28", outline="")
            photo = self.traffic_sprites.get(car.style)
            if photo is not None:
                step = max(1, round(photo.width() / max(2, half * 2)))
                key = car.style, step
                if key not in self.scaled_traffic_sprites:
                    self.scaled_traffic_sprites[key] = photo.subsample(step, step)
                c.create_image(x, y, image=self.scaled_traffic_sprites[key], anchor="s")
                if car.stopped_for > 0:
                    for side in (-1, 1):
                        lamp = x + side*half*.72
                        c.create_line(lamp-half*.18, y-roof*.26, lamp+half*.18, y-roof*.26,
                                      fill="#ff4945", width=max(1, round(half*.16)))
                continue
            c.create_polygon(x-half, y, x-half, y-roof*.58, x-half*.64, y-roof,
                             x+half*.64, y-roof, x+half, y-roof*.58, x+half, y,
                             fill=color, outline="#29333a")
            c.create_polygon(x-half*.55, y-roof*.85, x+half*.55, y-roof*.85,
                             x+half*.72, y-roof*.55, x-half*.72, y-roof*.55,
                             fill="#202e37", outline="")
            for side in (-1, 1):
                c.create_line(x+side*half*.55, y-roof*.24, x+side*half*.86, y-roof*.24,
                              fill="#ff4945" if car.stopped_for > 0 else "#b84e45", width=max(1, round(half*.15)))
        y = y1 - 31
        x = player_x
        c.create_oval(x-84, y-19, x+84, y+4, fill="#171f28", outline="")
        if self.car_sprite is not None:
            c.create_image(x, y, image=self.car_sprite, anchor="s")
        else:
            c.create_polygon(x-60,y-6, x-65,y-46, x-38,y-79, x+38,y-79,
                             x+65,y-46, x+60,y-6, fill="#526b83", outline="#a4bacb")
        if dark:
            self.draw_canvas_weather(c, x1-x0, y1-y0, True, False, 0)
            for side in (-1, 1):
                c.create_line(x+side*42,y-64, x+side*61,y-65, fill="#ff3933", width=3)
        if live and brake:
            if self.car_sprite is not None:
                for side in (-1, 1):
                    lamp = x + side * 54
                    c.create_line(lamp-13, y-65, lamp+13, y-65, fill="#ff666b", width=3)
            c.create_rectangle(x-35, y+10, x+35, y+26, fill="#5c272f", outline="")
            self.text(c, x, y+18, "BRAKE", 9, "#ffd2d3", True, anchor="center")
        if signal:
            c.create_line(x+signal*60,y-65, x+signal*70,y-67, fill="#ffb52d", width=5)
        self.text(c, x0+16, y0+22, "DRIVING VIEW", 10, MUTED, True)
        self.text(c, x1-16, y0+22, "LIVE" if live else "NO LIVE DATA",
                  10, TEAL if live else MUTED, True, anchor="e")

    @staticmethod
    def draw_canvas_weather(canvas, width, height, dark, rain, now):
        if dark:
            canvas.create_rectangle(0, 0, width, height, fill="#10203a", outline="", stipple="gray50")
        if rain:
            for i in range(96):
                x = ((i * 37) % 101) * width / 100
                y = (i * 53 / 97 + now * .9) % 1 * height
                canvas.create_line(x, y, x-width*.012, y+height*.055, fill="#a2c2dd")

    @staticmethod
    def draw_city(c, x0, y0, x1, y1, center, horizon, near_width, far_width, distance):
        """Project building corners along the same vanishing point as the road."""
        palettes = (
            ("#3b4652", "#2c3844", "#7e939e"),
            ("#534b53", "#3c3843", "#a89380"),
            ("#344c57", "#293e49", "#83a8ae"),
        )
        phase = (distance % 12000) / 12000
        block = distance // 12000
        span = far_width - near_width
        for slot in range(11):
            far = max(0.01, ((slot + phase) / 11) ** 2)
            near = min(1, ((slot + phase + 0.88) / 11) ** 2)
            for side in (-1, 1):
                front, wall, glass = palettes[(slot - block + (side > 0)) % len(palettes)]
                height = (y1-y0) * (0.64 + 0.11 * ((slot-block+side) % 3))
                f_x = center + side * (near_width + (span + 27)*far)
                n_x = center + side * (near_width + (span + 27)*near)
                limit = x0+1 if side < 0 else x1-1
                if (n_x-limit)*side >= 0 and (f_x-limit)*side >= 0:
                    continue
                f_x = max(x0+1, min(x1-1, f_x))
                n_x = max(x0+1, min(x1-1, n_x))
                f_y = horizon + (y1-horizon)*far
                n_y = horizon + (y1-horizon)*near
                f_top, n_top = max(y0+1, f_y-height*far), max(y0+1, n_y-height*near)
                outer = max(x0+1, min(x1-1, n_x + side*(x1-x0)*0.26*near))
                c.create_polygon(f_x,f_top, n_x,n_top, n_x,n_y, f_x,f_y,
                                 fill=wall, outline="#26333d")
                c.create_polygon(n_x,n_top, outer,n_top, outer,n_y, n_x,n_y,
                                 fill=front, outline="#26333d")
                if abs(n_x-f_x) < 12 or n_y-n_top < 14:
                    continue
                for row in range(1, 5):
                    position = row / 5.0
                    left_y = f_top + (f_y-f_top)*position
                    right_y = n_top + (n_y-n_top)*position
                    c.create_line(f_x,left_y, n_x,right_y, fill=glass,
                                  width=max(1, int(5*near)), dash=(4, 4))

    def update(self):
        self.finish_connection()
        now = time.monotonic()
        dt = min(.1, now - self.last_update)
        self.last_update = now
        if self.device is not None:
            self.read_frames()
        live = self.last_frame is not None and now - self.last_frame < 1
        demo = self.demo_since is not None
        if demo and not self.crashed:
            if self.filming:
                self.cabin = CabinFrame(*self.filming.advance(self, now, dt))
                self.cabin_at = self.rpm_at = now
                self.rpm = 800 + 65*self.state[0]
                self.status.set("촬영 데모 · 모의 입력 | " + self.filming.caption)
            else:
                self.advance_demo(now, dt)
        if self.device is not None:
            self.service_hazard(now)
            self.service_board(now)
            if not self.crashed and self.device is not None:
                status = {"arming": "Connected · release accelerator to arm",
                          "ready": "Receiving · drive enabled",
                          "lost": "Drive stopped · select Connect to restart"}
                self.status.set(status[self.board_state])
        self.advance_traffic(live, demo, dt)
        self.render(live, self.device is not None, demo, dt)
        self.update_steering_panel(now)
        self.update_timer = self.root.after(24, self.update)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="AURON Driving Dashboard")
    startup = parser.add_mutually_exclusive_group()
    startup.add_argument("--port", help="Connect to this Bluetooth serial port on startup")
    startup.add_argument("--showcase", action="store_true", help="Play the offline filming demonstration")
    options = parser.parse_args()
    window = tk.Tk()
    window.title("AURON Driving Dashboard")
    window.geometry("1180x690")
    window.minsize(760, 490)
    dashboard = Dashboard(window)
    if options.port:
        dashboard.port.set(options.port)
        window.after(300, dashboard.connect)
    elif options.showcase:
        window.state("zoomed")
        window.after(300, dashboard.start_filming)
    window.mainloop()
