"""Windows OpenGL viewport for the AURON dashboard."""

import ctypes as C
import math
import random
import sys
import time
import tkinter as tk
from ctypes import wintypes as W
from dataclasses import dataclass
from pathlib import Path


GL_QUADS = 0x0007
GL_TRIANGLES = 0x0004
GL_TRIANGLE_FAN = 0x0006
GL_TEXTURE_2D = 0x0DE1
GL_DEPTH_TEST = 0x0B71
GL_FOG = 0x0B60
GL_BLEND = 0x0BE2
GL_ALPHA_TEST = 0x0BC0
GL_RGB = 0x1907
GL_RGBA = 0x1908
GL_UNSIGNED_BYTE = 0x1401
LANE_WIDTH = 3.5
LANE_COUNT = 6
ROAD_EDGE = LANE_COUNT * LANE_WIDTH / 2
PLAYER_CENTRE = LANE_WIDTH / 2
LATERAL_LIMIT_MM = 3500
PLAYER_Z = -7.68
COLLISION_HALF_WIDTH = 1.82
COLLISION_HALF_LENGTH = 4.15
GL_LINES = 0x0001


def road_position(lateral_mm):
    fraction = max(-1.0, min(1.0, lateral_mm / LATERAL_LIMIT_MM))
    # Raise sensitivity near centre while retaining the full travel at either edge.
    fraction = fraction * (1.65 - .65 * abs(fraction))
    outer_lane = ROAD_EDGE - LANE_WIDTH / 2
    travel = outer_lane + PLAYER_CENTRE if fraction < 0 else outer_lane - PLAYER_CENTRE
    return PLAYER_CENTRE + fraction * travel


def board_lateral(road_x):
    offset = road_x - PLAYER_CENTRE
    outer = ROAD_EDGE - LANE_WIDTH / 2
    travel = outer + PLAYER_CENTRE if offset < 0 else outer - PLAYER_CENTRE
    ratio = min(1., abs(offset) / travel)
    fraction = 2 * ratio / (1.65 + math.sqrt(1.65**2 - 2.6*ratio))
    return math.copysign(fraction * LATERAL_LIMIT_MM, offset)


def steering_goal(target_x, lateral_mm, lateral_rate, speed):
    """Convert lane centre to board coordinates, compensating for measured wheel lag."""
    error = board_lateral(target_x) - lateral_mm
    if abs(error) < 15 and abs(lateral_rate) < 65:
        return 0
    # Board integrates measured MX deflection: d(lateral_mm)/dt = speed_mm_s * input/10000.
    requested_rate = 1.35 * error - .52 * lateral_rate
    gain = 10000 / (max(speed, 18) * 1000 / 3.6)
    return round(max(-850, min(850, requested_rate * gain)))


def swept_collision(previous_x, player_x, car_x, previous_gap, gap, *,
                    half_width=COLLISION_HALF_WIDTH, half_length=COLLISION_HALF_LENGTH):
    """Intersect relative motion with the combined vehicle footprint in one frame."""
    enter, leave = 0.0, 1.0
    for start, end, half_size in ((previous_x - car_x, player_x - car_x, half_width),
                                  (previous_gap, gap, half_length)):
        delta = end - start
        if abs(delta) < 1e-9:
            if abs(start) > half_size:
                return False
            continue
        first, last = sorted(((-half_size - start) / delta, (half_size - start) / delta))
        enter, leave = max(enter, first), min(leave, last)
        if enter > leave:
            return False
    return True


@dataclass
class TrafficCar:
    x: float
    gap: float
    style: int
    wheel_angle: float = 0.0
    stopped_for: float = 0.0
    speed_kmh: float = 0.0


@dataclass(frozen=True)
class TrafficStyle:
    filename: str
    crop: tuple
    color: tuple
    height_scale: float
    rear_roof: float
    rear_sill: float
    fascia_crop: tuple


TRAFFIC_STYLES = (
    TrafficStyle('traffic_crossover.png', (127, 192, 1125, 1120),
                 (.75, .77, .78), 1.16, .98, 1.62, (195, 536, 1062, 905)),
    TrafficStyle('traffic_sedan.png', (95, 220, 1160, 1118),
                 (.37, .13, .17), 1.01, .49, 1.21, (156, 554, 1098, 897)),
    TrafficStyle('traffic_hatchback.png', (76, 114, 1180, 1157),
                 (.20, .29, .41), 1.10, 1.12, 1.72, (151, 544, 1109, 926)),
)
PLAYER_STYLE = TrafficStyle('auron_sedan.png', (0, 0, 169, 150),
                            (.23, .36, .49), .92, .32, 1.22, (12, 73, 157, 120))
VEHICLE_STYLES = (*TRAFFIC_STYLES, PLAYER_STYLE)
PLAYER_STYLE_INDEX = len(TRAFFIC_STYLES)
WHEEL_LIST_OFFSET = len(VEHICLE_STYLES)


def read_cutout(master, filename, crop=None):
    photo = tk.PhotoImage(master=master, file=str(Path(__file__).with_name(filename)))
    if crop is None:
        return photo
    cropped = tk.PhotoImage(master=master)
    cropped.tk.call(str(cropped), 'copy', str(photo), '-from', *crop)
    return cropped


class TrafficLane:
    REAR_LIMIT = -COLLISION_HALF_LENGTH
    FRONT_LIMIT = 166.0
    MIN_HEADWAY = 46.0
    MAX_HEADWAY = 82.0

    def __init__(self, lane, speed_kmh, rng):
        self.x = (lane + .5) * LANE_WIDTH - ROAD_EDGE
        self.speed_kmh = speed_kmh
        self.rng = rng
        self.cars = []
        gap = rng.uniform(62.0, 116.0)
        while gap <= self.FRONT_LIMIT:
            self.cars.append(self.new_car(gap))
            gap += rng.uniform(self.MIN_HEADWAY, self.MAX_HEADWAY)
        self.headway = gap - self.cars[-1].gap

    def new_car(self, gap):
        return TrafficCar(self.x, gap, self.rng.randrange(len(TRAFFIC_STYLES)), speed_kmh=self.speed_kmh)

    def advance(self, player_speed_kmh, dt, warmup):
        if dt <= 0:
            return
        leader = None
        for car in reversed(self.cars):
            stopped = car.stopped_for > 0
            car.stopped_for = max(0, car.stopped_for - dt)
            speed = 0.0 if stopped else min(self.speed_kmh, car.speed_kmh + 9*dt)
            if warmup and not stopped:
                speed = max(player_speed_kmh, speed)
            travel = speed * dt / 3.6
            if leader is not None:
                travel = min(travel, max(0.0, leader.gap + player_speed_kmh*dt/3.6 - 7.5 - car.gap))
            car.speed_kmh = travel * 3.6 / dt
            car.wheel_angle = (car.wheel_angle + math.degrees(travel / .33)) % 360
            car.gap += travel - player_speed_kmh * dt / 3.6
            leader = car
        self.cars[:] = [car for car in self.cars if self.REAR_LIMIT <= car.gap <= self.FRONT_LIMIT]

        if self.cars and self.FRONT_LIMIT - self.cars[-1].gap < self.headway:
            return
        self.cars.append(self.new_car(self.FRONT_LIMIT))
        self.headway = self.rng.uniform(self.MIN_HEADWAY, self.MAX_HEADWAY)


class Traffic:
    WARMUP_SPEED_KMH = 50
    RECOVERY_DT = .06
    RECOVERY_STEPS = 75  # 4.5 seconds, the same lookahead as a normal merge

    def __init__(self, rng=None):
        rng = rng if rng is not None else random.Random()
        self.warmup = True
        self.lanes = [TrafficLane(lane, speed, rng)
                      for lane, speed in enumerate((46, 43, 39, 36, 42, 40))]

    @property
    def cars(self):
        return (car for lane in self.lanes for car in lane.cars)

    def advance(self, player_speed_kmh, dt):
        if player_speed_kmh >= self.WARMUP_SPEED_KMH:
            self.warmup = False
        for lane in self.lanes:
            lane.advance(player_speed_kmh, dt, self.warmup)

    def brake_lead(self, player_x, speed=50):
        lane = min(self.lanes, key=lambda lane: abs(lane.x - player_x))
        lead = next((car for car in lane.cars if car.gap > 0), None)
        if lead is None:
            lead = lane.new_car(max(36., speed/3.6*3))
            lane.cars.append(lead)
            lane.cars.sort(key=lambda car: car.gap)
        lead.speed_kmh = 0.
        lead.stopped_for = max(6., min(20., lead.gap / (max(30., speed)/3.6) + 2))
        return lead

    @staticmethod
    def following_limit(lane, cruise):
        lead = next((c for c in lane.cars if c.gap >= 0), None)
        if lead is None:
            return cruise
        free = max(0., lead.gap - COLLISION_HALF_LENGTH - 3.)
        following = math.sqrt(3.2**2 + (lead.speed_kmh/3.6)**2 + 8.*free) - 3.2
        # When boxed in, reserve 0.75 s of control latency and 6 m/s² braking
        # distance even if the ultrasonic event stops the lead car instantly.
        emergency = math.sqrt(4.5**2 + 12.*free) - 4.5
        return min(cruise, int(3.6 * min(following, emergency)))

    def merge_room(self, player_x, target, speed, cruise, lateral_rate):
        """Forecast the two car footprints while steering, including wheel response time."""
        cars = [car for lane in self.lanes
                if min(player_x, target.x)-2.1 <= lane.x <= max(player_x, target.x)+2.1
                for car in lane.cars]
        lateral = board_lateral(player_x)
        wheel = max(-850., min(850., lateral_rate * 36. / max(speed, 1.)))
        travel = 0.
        dt = .15
        room = TrafficLane.FRONT_LIMIT
        for step in range(30):
            t = step * dt
            x = road_position(lateral)
            for car in cars:
                # Keep the destination clear from the command onward. The real
                # wheel can start earlier than the conservative source-exit forecast.
                if car.x != target.x and abs(x-car.x) > COLLISION_HALF_WIDTH + .26:
                    continue
                gap = car.gap + car.speed_kmh*t/3.6 - travel
                if abs(gap) < COLLISION_HALF_LENGTH + 4.:
                    return None
                if car.x == target.x and gap > 0:
                    room = min(room, gap)
            goal = steering_goal(target.x, lateral, lateral_rate, speed) if step >= 2 else wheel
            wheel += .42 * (goal-wheel)
            next_speed = speed + max(-25.2*dt, min(10.8*dt, cruise-speed))
            travel += (speed+next_speed) * dt / 7.2
            speed = next_speed
            lateral_rate = speed * (wheel if abs(wheel) >= 48 else 0.) / 36.
            lateral += lateral_rate * dt
        return room

    def _steps_before_contact(self, cars, player_x, aim, speed, requested, lateral_rate):
        """Predict an immediate correction using encoder velocity and wheel lag."""
        dt = self.RECOVERY_DT
        lateral = board_lateral(player_x)
        wheel = max(-850., min(850., lateral_rate*36./max(speed, 1.)))
        travel = 0.
        for i in range(self.RECOVERY_STEPS):
            goal = steering_goal(aim, lateral, lateral_rate, speed)
            wheel += (goal-wheel)*dt/.23
            next_speed = speed + max(-25.2*dt, min(10.8*dt, requested-speed))
            next_travel = travel + (speed+next_speed)*dt/7.2
            lateral_rate = next_speed*(wheel if abs(wheel) >= 48 else 0.)/36.
            lateral = max(-LATERAL_LIMIT_MM, min(LATERAL_LIMIT_MM, lateral + lateral_rate*dt))
            next_x = road_position(lateral)
            for c in cars:
                gap = c.gap + c.speed_kmh*i*dt/3.6 - travel
                next_gap = c.gap + c.speed_kmh*(i+1)*dt/3.6 - next_travel
                # Use both ends of each segment. A car just behind us can
                # still overlap the side until its whole body is clear.
                if swept_collision(player_x, next_x, c.x, gap, next_gap,
                                   half_width=COLLISION_HALF_WIDTH+.05,
                                   half_length=COLLISION_HALF_LENGTH+.6):
                    return i
            player_x, speed, travel = next_x, next_speed, next_travel
        return self.RECOVERY_STEPS

    def _recover_merge(self, player_x, speed, cruise, limit, lateral_rate):
        # The normal merge assumes the old wheel command may persist. When all
        # routes fail that screen, check what a steering correction sent now
        # can actually reach on either side of the current position.
        refuges = sorted((l for l in self.lanes if abs(l.x-player_x) <= LANE_WIDTH),
                         key=lambda l: abs(l.x-player_x))
        cars = tuple(self.cars)
        longest, safest_stop = -1, player_x
        for requested in dict.fromkeys((cruise, limit, 0)):
            aims = [l.x for l in refuges
                    if not requested or all(abs(c.gap) > COLLISION_HALF_LENGTH+1. for c in l.cars)]
            if not requested:
                aims.append(player_x)  # countersteer to arrest lateral drift while braking
            for aim in aims:
                clear = self._steps_before_contact(cars, player_x, aim, speed, requested, lateral_rate)
                if clear == self.RECOVERY_STEPS:
                    return aim, requested
                if not requested and (clear > longest or (clear == longest and aim == player_x)):
                    longest, safest_stop = clear, aim
        return safest_stop, 0

    def plan(self, player_x, target_x, speed, cruise=65, lateral_rate=0.):
        """Keep cruising through an available adjacent gap. Follow only when boxed in."""
        current = min(range(len(self.lanes)), key=lambda i: abs(self.lanes[i].x-target_x))
        lane = self.lanes[current]
        # A previous emergency stop may have held a position between centres.
        target_x = lane.x
        limit = self.following_limit(lane, cruise)
        merging = abs(player_x - target_x) > .30
        if merging:
            if self.merge_room(player_x, lane, speed, cruise, lateral_rate) is not None:
                return target_x, cruise
            occupied = [l for l in self.lanes if abs(l.x-player_x) <= COLLISION_HALF_WIDTH+.4]
            limit = min([limit] + [self.following_limit(l, cruise) for l in occupied])
            # If traffic changes halfway across, consider routes reachable from
            # the car's measured position before requesting any slowdown.
            nearest = min(range(len(self.lanes)), key=lambda i: abs(self.lanes[i].x-player_x))
            candidates = (nearest-1, nearest, nearest+1)
        else:
            lead = next((c for c in lane.cars if c.gap >= 0), None)
            if lead is None:
                return target_x, cruise
            closing = max(0., cruise-lead.speed_kmh) / 3.6
            if limit == cruise and (closing < .55 or lead.gap > 23. + speed*.30 + 5.8*closing):
                return target_x, cruise
            candidates = (current-1, current+1)
        choices = []
        for i in candidates:
            if 0 <= i < len(self.lanes) and i != current:
                adjacent = self.lanes[i]
                room = self.merge_room(player_x, adjacent, speed, cruise, lateral_rate)
                if room is not None:
                    choices.append((room, adjacent.x))
        if choices:
            return max(choices)[1], cruise
        if merging:
            return self._recover_merge(player_x, speed, cruise, limit, lateral_rate)
        return target_x, limit

class PixelFormat(C.Structure):
    _fields_ = [('size', W.WORD), ('version', W.WORD), ('flags', W.DWORD),
                ('pixel_type', W.BYTE), ('color_bits', W.BYTE),
                ('channels', W.BYTE * 13), ('depth_bits', W.BYTE),
                ('stencil_bits', W.BYTE), ('aux_buffers', W.BYTE),
                ('layer_type', W.BYTE), ('reserved', W.BYTE),
                ('layer_mask', W.DWORD), ('visible_mask', W.DWORD), ('damage_mask', W.DWORD)]


def bind(library, name, result, *arguments):
    function = getattr(library, name)
    function.restype = result
    function.argtypes = arguments
    return function


class OpenGLWindow:
    def __init__(self, panel):
        if sys.platform != 'win32':
            raise OSError('The OpenGL viewport uses Windows WGL.')
        self.user = C.WinDLL('user32', use_last_error=True)
        self.gdi = C.WinDLL('gdi32', use_last_error=True)
        self.gl = C.WinDLL('opengl32', use_last_error=True)
        self.hwnd = self.dc = self.context = None
        self.pixels = (0, 0)
        handle, integer = C.c_void_p, C.c_int
        pfd = C.POINTER(PixelFormat)
        create = bind(self.user, 'CreateWindowExW', handle, W.DWORD, W.LPCWSTR, W.LPCWSTR,
                      W.DWORD, integer, integer, integer, integer, handle, handle, handle, handle)
        self.destroy = bind(self.user, 'DestroyWindow', W.BOOL, handle)
        get_dc = bind(self.user, 'GetDC', handle, handle)
        self.release_dc = bind(self.user, 'ReleaseDC', integer, handle, handle)
        self.move = bind(self.user, 'MoveWindow', W.BOOL, handle, integer, integer,
                         integer, integer, W.BOOL)
        choose = bind(self.gdi, 'ChoosePixelFormat', integer, handle, pfd)
        set_format = bind(self.gdi, 'SetPixelFormat', W.BOOL, handle, integer, pfd)
        self.swap = bind(self.gdi, 'SwapBuffers', W.BOOL, handle)
        create_context = bind(self.gl, 'wglCreateContext', handle, handle)
        self.make_current = bind(self.gl, 'wglMakeCurrent', W.BOOL, handle, handle)
        self.delete_context = bind(self.gl, 'wglDeleteContext', W.BOOL, handle)
        try:
            style = 0x40000000 | 0x10000000 | 0x04000000  # Child, visible, clip siblings
            self.hwnd = create(0, 'STATIC', None, style, 0, 0, 1, 1,
                               panel.winfo_id(), None, None, None)
            if not self.hwnd:
                raise C.WinError(C.get_last_error())
            self.dc = get_dc(self.hwnd)
            pixel = PixelFormat(size=C.sizeof(PixelFormat), version=1, flags=0x25,
                                color_bits=32, depth_bits=24)
            index = choose(self.dc, C.byref(pixel))
            if not index or not set_format(self.dc, index, C.byref(pixel)):
                raise C.WinError(C.get_last_error())
            self.context = create_context(self.dc)
            if not self.context or not self.make_current(self.dc, self.context):
                raise C.WinError(C.get_last_error())
        except OSError:
            self.close()
            raise

        uint, GLfloat = C.c_uint, C.c_float
        arguments = {
            'ClearColor': (GLfloat,) * 4, 'Clear': (uint,), 'Enable': (uint,), 'Disable': (uint,),
            'Viewport': (integer,) * 4, 'MatrixMode': (uint,), 'LoadIdentity': (),
            'Frustum': (C.c_double,) * 6, 'Begin': (uint,), 'End': (),
            'Vertex3f': (GLfloat,) * 3, 'Color3f': (GLfloat,) * 3, 'Color4f': (GLfloat,) * 4,
            'TexCoord2f': (GLfloat,) * 2, 'Translatef': (GLfloat,) * 3, 'Rotatef': (GLfloat,) * 4,
            'Scalef': (GLfloat,) * 3,
            'PushMatrix': (), 'PopMatrix': (), 'Fogi': (uint, integer), 'Fogf': (uint, GLfloat),
            'Fogfv': (uint, C.POINTER(GLfloat)), 'BindTexture': (uint, uint),
            'GenTextures': (integer, C.POINTER(uint)), 'TexParameteri': (uint, uint, integer),
            'TexImage2D': (uint, integer, integer, integer, integer, integer, uint, uint, handle),
            'PixelStorei': (uint, integer), 'BlendFunc': (uint, uint), 'DepthMask': (C.c_ubyte,),
            'AlphaFunc': (uint, GLfloat),
            'ReadPixels': (integer, integer, integer, integer, uint, uint, handle),
            'ReadBuffer': (uint,),
            'NewList': (uint, uint), 'EndList': (), 'CallList': (uint,), 'DeleteLists': (uint, integer),
        }
        for function, signature in arguments.items():
            setattr(self, function, bind(self.gl, 'gl' + function, None, *signature))
        self.GenLists = bind(self.gl, 'glGenLists', uint, integer)

    def resize(self, width, height):
        if self.pixels != (width, height):
            self.move(self.hwnd, 0, 0, width, height, True)
            self.Viewport(0, 0, width, height)
            self.pixels = (width, height)

    def close(self):
        if self.context:
            self.make_current(None, None)
            self.delete_context(self.context)
            self.context = None
        if self.dc:
            self.release_dc(self.hwnd, self.dc)
            self.dc = None
        if self.hwnd:
            self.destroy(self.hwnd)
            self.hwnd = None


def approach(value, target, dt, rate):
    return value + (target - value) * -math.expm1(-dt * rate)


class DriveScene:
    def __init__(self, panel):
        self.panel = panel
        self.gl = OpenGLWindow(panel)
        self.reset_motion()
        self.sky = self.load_sky()
        self.tree_photo = self.load_cutout('pine_tree.png')
        self.vehicle_fascias = tuple(self.load_cutout(style.filename, style.fascia_crop)
                                     for style in VEHICLE_STYLES)
        self.player_glass = self.load_cutout(PLAYER_STYLE.filename, (31, 24, 138, 66))
        self.car_shadow = self.shadow_texture()
        self.headlight_beam = self.headlight_texture()
        self.asphalt = self.grain((62, 64, 67), 22, 162)
        self.grass = self.grain((49, 63, 41), 25, 827)
        self.gl.Fogi(0x0B65, 0x2601)  # Linear distance fog
        self.gl.Fogf(0x0B63, 35.0)
        self.gl.Fogf(0x0B64, 165.0)
        self.gl.Fogfv(0x0B66, (C.c_float * 4)(0.49, 0.54, 0.61, 1.0))
        self.gl.BlendFunc(0x0302, 0x0303)
        self.gl.AlphaFunc(0x0204, .44)
        self.vehicle_lists = self.gl.GenLists(WHEEL_LIST_OFFSET + 1)
        if self.vehicle_lists:
            for index, style in enumerate(VEHICLE_STYLES):
                self.gl.NewList(self.vehicle_lists + index, 0x1300)
                self.vehicle_body(style, self.vehicle_fascias[index])
                self.gl.EndList()
            self.gl.NewList(self.vehicle_lists + WHEEL_LIST_OFFSET, 0x1300)
            self.vehicle_wheel()
            self.gl.EndList()

    def reset_motion(self):
        self.distance = self.lateral = self.yaw = self.camera_x = 0.0

    def texture(self, width, height, pixels, repeat=True, channels=GL_RGB):
        g = self.gl
        handle = C.c_uint()
        g.GenTextures(1, C.byref(handle))
        g.BindTexture(GL_TEXTURE_2D, handle)
        g.PixelStorei(0x0CF5, 1)
        g.TexParameteri(GL_TEXTURE_2D, 0x2801, 0x2601)
        g.TexParameteri(GL_TEXTURE_2D, 0x2800, 0x2601)
        for wrap_axis in (0x2802, 0x2803):
            g.TexParameteri(GL_TEXTURE_2D, wrap_axis, 0x2901 if repeat else 0x2900)
        g.TexImage2D(GL_TEXTURE_2D, 0, channels, width, height, 0, channels,
                     GL_UNSIGNED_BYTE, C.create_string_buffer(pixels))
        return handle.value

    def load_sky(self):
        asset = Path(__file__).with_name('mountain_sky.png')
        try:
            original = tk.PhotoImage(master=self.panel, file=str(asset))
            photo = original.subsample(2, 2)
            # WGL's baseline renderer requires power-of-two texture sizes.
            width, height = 1024, 256
            x = (photo.width() - width) // 2
            y = photo.height() - height
            ppm = photo.tk.call(str(photo), 'data', '-format', 'ppm', '-from',
                                x, y, x + width, y + height)
            if isinstance(ppm, str):
                ppm = ppm.encode('latin-1')
            pixels = ppm[-width * height * 3:]
            if len(pixels) == width * height * 3:
                return self.texture(width, height, pixels, repeat=False)
        except (tk.TclError, UnicodeEncodeError):
            pass
        return 0

    def load_cutout(self, filename, crop=None):
        try:
            photo = read_cutout(self.panel, filename, crop)
            step = max(1, math.ceil(max(photo.width(), photo.height()) / 512))
            photo = photo.subsample(step, step)
            width, height = photo.width(), photo.height()
            padded_width = 1 << (width - 1).bit_length()
            padded_height = 1 << (height - 1).bit_length()
            samples = []
            for background in ('black', 'white'):
                ppm = photo.tk.call(str(photo), 'data', '-format', 'ppm', '-background', background)
                if isinstance(ppm, str):
                    ppm = ppm.encode('latin-1')
                if len(ppm) < 3 * width * height:
                    return None
                samples.append(ppm[-3 * width * height:])
        except (tk.TclError, UnicodeEncodeError):
            return None
        black, white = samples
        # Recover PNG alpha from the same cutout composited onto two solid colors.
        pixels = bytearray(4 * padded_width * padded_height)
        for y in range(height):
            for x in range(width):
                src = 3 * (y * width + x)
                alpha = 255 - max(white[src+i] - black[src+i] for i in range(3))
                if alpha > 0:
                    dst = 4 * (y * padded_width + x)
                    for channel in range(3):
                        pixels[dst+channel] = min(255, (255*black[src+channel] + alpha//2)//alpha)
                    pixels[dst+3] = alpha
        handle = self.texture(padded_width, padded_height, bytes(pixels), False, GL_RGBA)
        return handle, width / padded_width, height / padded_height

    def shadow_texture(self):
        pixels = bytearray()
        for iy in range(64):
            for ix in range(64):
                radius_sq = ((ix - 31.5) / 31.5) ** 2 + ((iy - 31.5) / 31.5) ** 2
                opacity = .75 * max(0.0, 1.0 - radius_sq) ** 1.4
                pixels.extend((9, 11, 14, int(opacity * 255)))
        return self.texture(64, 64, bytes(pixels), False, GL_RGBA)

    def headlight_texture(self):
        pixels = bytearray()
        for row in range(128):
            along = row / 127
            brightness = .57 * (1.-along)**1.3 * min(1., .22+along*16.)
            for col in range(64):
                across = (col-31.5) / 31.5
                alpha = brightness * (1.-across**2)**2
                pixels.extend((255, 242, 210, round(255*alpha)))
        return self.texture(64, 128, bytes(pixels), False, GL_RGBA)

    def cutout(self, photo, vertices):
        handle, u, v = photo
        self.gl.Enable(GL_ALPHA_TEST)
        self.textured(handle, vertices, ((0, v), (u, v), (u, 0), (0, 0)))
        self.gl.Disable(GL_ALPHA_TEST)

    def grain(self, base, variation, seed):
        rng = random.Random(seed)
        pixels = bytearray()
        for y in range(64):
            for x in range(64):
                light = rng.gauss(0, variation / 4) + 3 * math.sin(x * math.pi / 16)
                light += 2 * math.cos(y * math.pi / 8)
                pixels.extend(max(0, min(255, round(channel + light))) for channel in base)
        return self.texture(64, 64, bytes(pixels))

    def face(self, color, points, mode=GL_QUADS):
        g = self.gl
        g.Color3f(*color)
        g.Begin(mode)
        for point in points:
            g.Vertex3f(*point)
        g.End()

    def shaded_face(self, points, colors):
        g = self.gl
        g.Begin(GL_QUADS)
        for point, color in zip(points, colors):
            g.Color3f(*color)
            g.Vertex3f(*point)
        g.End()

    def ground(self, x0, x1, z0, z1, y, color):
        self.face(color, ((x0, y, z0), (x1, y, z0), (x1, y, z1), (x0, y, z1)))

    def box(self, x0, x1, y0, y1, z0, z1, color):
        back = ((x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0))
        front = ((x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1))
        for indices, light in (((0, 1, 2, 3), .78), ((4, 5, 6, 7), .71),
                               ((0, 4, 7, 3), .64), ((1, 5, 6, 2), .88),
                               ((3, 2, 6, 7), 1.0)):
            points = back + front
            self.face(tuple(value * light for value in color), [points[i] for i in indices])

    def textured(self, handle, vertices, uv):
        g = self.gl
        g.Color3f(1.0, 1.0, 1.0)
        g.Enable(GL_TEXTURE_2D)
        g.BindTexture(GL_TEXTURE_2D, handle)
        g.Begin(GL_QUADS)
        for point, coord in zip(vertices, uv):
            g.TexCoord2f(*coord)
            g.Vertex3f(*point)
        g.End()
        g.Disable(GL_TEXTURE_2D)

    def draw_sky(self):
        g = self.gl
        g.Disable(GL_DEPTH_TEST)
        g.Disable(GL_FOG)
        g.DepthMask(0)
        vertices = ((-1, .22, 0), (1, .22, 0), (1, 1, 0), (-1, 1, 0))
        if self.sky:
            offset = .018 * self.camera_x
            self.textured(self.sky, vertices,
                          ((.06+offset, 1), (.94+offset, 1), (.94+offset, 0), (.06+offset, 0)))
        else:
            self.face((.38, .57, .74), vertices)
        g.DepthMask(1)
        g.Enable(GL_DEPTH_TEST)
        g.Enable(GL_FOG)

    @staticmethod
    def positions(distance, spacing, limit=165):
        return ((i, distance - i * spacing)
                for i in range(math.floor((distance - 8) / spacing),
                               math.ceil((distance + limit) / spacing)))

    def road(self, distance):
        depth = (distance % 8.0) / 8.0
        for handle, width, y, scale in ((self.grass, 110, -.055, 3.5),
                                        (self.asphalt, ROAD_EDGE + .92, 0.0, 1.5)):
            self.textured(handle, ((-width, y, 8), (width, y, 8), (width, y, -186),
                                   (-width, y, -186)),
                          ((0, depth), (width * scale, depth), (width * scale, 97+depth),
                           (0, 97+depth)))
        for side in (-1, 1):
            edge = sorted((side * (ROAD_EDGE - .05), side * (ROAD_EDGE + .075)))
            self.ground(*edge, 6, -175, .016, (.84, .84, .81))
            rail = sorted((side * (ROAD_EDGE + 1.13), side * (ROAD_EDGE + 1.25)))
            self.box(*rail, .61, .77, 5, -170, (.56, .59, .61))
            for index, z in self.positions(distance, 4.0):
                self.box(*rail, -.03, .75, z, z-.11, (.43, .46, .47))
                if index % 3 == 0:
                    self.box(*rail, .77, .86, z, z-.12, (.92, .85, .64))
        for _, z in self.positions(distance, 11):
            for lane in range(1, LANE_COUNT):
                line = lane * LANE_WIDTH - ROAD_EDGE
                self.ground(line-.065, line+.065, z, z-4.1, .018, (.85, .86, .84))

    def scenery(self, distance):
        for index, z in self.positions(distance, 8.0):
            for side in (-1, 1):
                rng = random.Random(index * 263 + side * 101)
                x = side * (ROAD_EDGE + rng.uniform(2.5, 13.5))
                height = rng.uniform(3.0, 7.8)
                width = height * rng.uniform(.18, .33)
                if self.tree_photo is not None:
                    for px, pz, size in ((x, z, height), (x + side*9.0, z-3, height*.83)):
                        left, right = px-size*.33, px+size*.33
                        self.cutout(self.tree_photo, ((left,-.06,pz), (right,-.06,pz),
                                                     (right,size,pz), (left,size,pz)))
                    continue
                self.box(x-.11, x+.11, -.04, height*.60, z+.12, z-.12, (.27, .23, .16))
                for layer in range(3):
                    y = height * (.26 + .19 * layer)
                    radius = width * (1.0 - .22*layer)
                    tip = (x + .13, y + height*.44, z)
                    for turn in range(6):
                        angles = (turn*math.pi/3, (turn+1)*math.pi/3)
                        points = [(x + radius*math.cos(a), y, z + radius*math.sin(a)) for a in angles]
                        light = (.68 + .23 * math.cos(angles[0] - .7)) * rng.uniform(.8, 1.2)
                        self.face((.27*light, .41*light, .27*light), points + [tip], GL_TRIANGLES)

    def draw_car_shadow(self, half_width, rear, front):
        g = self.gl
        g.Enable(GL_BLEND)
        g.DepthMask(0)
        self.textured(self.car_shadow, ((-half_width,.022,rear), (half_width,.022,rear),
                                       (half_width,.022,front), (-half_width,.022,front)),
                      ((0,0), (1,0), (1,1), (0,1)))
        g.DepthMask(1)
        g.Disable(GL_BLEND)

    def vehicle_body(self, style, fascia):
        color = style.color
        rocker = ((-.77,.24,2.15), (.77,.24,2.15), (.91,.28,1.76), (.91,.27,-1.84),
                  (.74,.30,-2.18), (-.74,.30,-2.18), (-.91,.27,-1.84), (-.91,.28,1.76))
        waist = ((-.84,.43,2.25), (.84,.43,2.25), (.97,.48,1.79), (.94,.49,-1.91),
                 (.78,.47,-2.22), (-.78,.47,-2.22), (-.94,.49,-1.91), (-.97,.48,1.79))
        shoulder = ((-.79,.88,2.08), (.79,.88,2.08), (.93,.86,1.74), (.90,.81,-1.82),
                    (.75,.73,-2.13), (-.75,.73,-2.13), (-.90,.81,-1.82), (-.93,.86,1.74))
        for i, light in enumerate((.81,.88,.83,.86,.60,.76,.68,.73)):
            n = (i + 1) % len(waist)
            self.face(tuple(c * light * .71 for c in color), (rocker[i], rocker[n], waist[n], waist[i]))
            low = tuple(c * light * .79 for c in color)
            high = tuple(min(1, c * light * 1.16 + .046) for c in color)
            self.shaded_face((waist[i], waist[n], shoulder[n], shoulder[i]), (low, low, high, high))
        self.face(color, shoulder, GL_TRIANGLE_FAN)

        sill = ((-.76,.88,style.rear_sill), (.76,.88,style.rear_sill),
                (.74,.84,-1.32), (-.74,.84,-1.32))
        roof = ((-.56,1.32,style.rear_roof), (.56,1.32,style.rear_roof),
                (.59,1.34,-.62), (-.59,1.34,-.62))
        for i, light in enumerate((.66,.91,.74,.63)):
            n = (i + 1) % len(roof)
            self.face(tuple(c * light for c in color), (sill[i], sill[n], roof[n], roof[i]))
            glass = ((.15,.21,.26), (.21,.30,.37), (.25,.34,.39), (.13,.19,.24))[i]
            outward = ((0, 0, .012), (.012, 0, 0), (0, 0, -.012), (-.012, 0, 0))[i]
            panes = ((.09,.91),) if i % 2 == 0 else ((.08,.47), (.51,.92))
            for start, end in panes:
                window = []
                for t, u in ((.08,start), (.08,end), (.90,end), (.90,start)):
                    near = tuple(a + (b - a) * t for a, b in zip(sill[i], roof[i]))
                    far = tuple(a + (b - a) * t for a, b in zip(sill[n], roof[n]))
                    window.append(tuple(a + (b - a) * u + shift for a, b, shift in zip(near, far, outward)))
                if i == 0 and style is PLAYER_STYLE and self.player_glass is not None:
                    self.cutout(self.player_glass, window)
                else:
                    low = tuple(c * .63 for c in glass)
                    high = tuple(c * 1.16 + .035 for c in glass)
                    self.shaded_face(window, (low, low, high, high))
            if i % 2:
                side = 1 if i == 1 else -1
                x0, x1 = sorted((side*.81, side*1.02))
                self.box(x0, x1, .88, .99, -.92, -1.12, color)
                for handle_z in (-.45, .58):
                    x0, x1 = sorted((side*.917, side*.947))
                    self.box(x0, x1, .777, .814, handle_z+.095, handle_z-.073,
                             tuple(c*.70 for c in color))
        crown = ((-.45,1.37,style.rear_roof-.13), (.45,1.37,style.rear_roof-.13),
                 (.49,1.39,-.49), (-.49,1.39,-.49))
        roof_high = tuple(min(1, c * 1.16 + .07) for c in color)
        roof_low = tuple(c * .92 for c in color)
        for i in range(len(roof)):
            n = (i + 1) % len(roof)
            self.shaded_face((roof[i], roof[n], crown[n], crown[i]), (roof_low, roof_low, roof_high, roof_high))
        self.face(roof_high, crown)
        if style is PLAYER_STYLE:
            self.shaded_face(((-.34,1.384,.09), (.34,1.384,.09), (.384,1.400,-.40), (-.384,1.400,-.40)),
                             ((.093,.14,.18), (.093,.14,.18), (.20,.27,.33), (.20,.27,.33)))

        if fascia is not None:
            self.cutout(fascia, ((-.83,.43,2.257), (.83,.43,2.257),
                                (.78,.84,2.102), (-.78,.84,2.102)))
        self.box(-.70, .70, .29, .36, 2.22, 2.12, (.12,.14,.15))
        if style is PLAYER_STYLE:
            self.box(-.70, .70, .827, .873, 2.13, 1.99, (.20,.28,.35))
            self.box(-.25, .25, .485, .58, 2.24, 2.19, (.48,.54,.59))
            self.box(-.17, .17, .518, .548, 2.244, 2.23, (.14,.19,.23))
            for center in (-.61, .61):
                self.box(center-.098, center+.098, .269, .336, 2.20, 2.07, (.44,.48,.51))
                self.box(center-.075, center+.075, .284, .319, 2.205, 2.15, (.072,.082,.09))
        for side in (-1, 1):
            x0, x1 = sorted((side*.80, side*.90))
            self.box(x0, x1, .62, .72, 1.98, 1.78, (.59,.095,.092))
            x0, x1 = sorted((side*.54, side*.83))
            self.box(x0, x1, .54, .63, -2.02, -2.18, (.74,.77,.75))

    def vehicle_wheel(self):
        points = [(math.sin(i * math.tau / 14), math.cos(i * math.tau / 14)) for i in range(14)]
        for i, (y, z) in enumerate(points):
            ny, nz = points[(i + 1) % len(points)]
            self.face((.063,.068,.073), ((-.115,y*.33,z*.33), (.115,y*.33,z*.33),
                                         (.115,ny*.33,nz*.33), (-.115,ny*.33,nz*.33)))
        for radius, x, color in ((.33,.115,(.081,.086,.092)), (.218,.118,(.30,.32,.34)),
                                 (.169,.120,(.098,.11,.12))):
            self.face(color, [(x,y*radius,z*radius) for y, z in points], GL_TRIANGLE_FAN)
        for i in range(5):
            radians = i * math.tau / 5
            self.face((.52,.55,.57), ((.122,0,0), (.122,.187*math.sin(radians-.17),.187*math.cos(radians-.17)),
                                     (.122,.187*math.sin(radians+.17),.187*math.cos(radians+.17))), GL_TRIANGLES)

    def draw_vehicle(self, x, z, style_index, wheel_angle, *, yaw=0, brake=False):
        g = self.gl
        style = VEHICLE_STYLES[style_index]
        g.PushMatrix()
        g.Translatef(x, 0, z)
        g.Rotatef(yaw, 0, 1, 0)
        if style_index == PLAYER_STYLE_INDEX:
            g.Scalef(.94, 1, .92)
        self.draw_car_shadow(1.34, 2.78, -2.75)
        self.draw_car_shadow(1.10, 2.59, -2.48)
        g.Scalef(1, style.height_scale, 1)
        if self.vehicle_lists:
            g.CallList(self.vehicle_lists + style_index)
        else:
            self.vehicle_body(style, self.vehicle_fascias[style_index])
        if brake:
            for side in (-1, 1):
                inner, outer = side*.38, side*.76
                self.face((1,.18,.105), ((inner,.718,2.153), (outer,.727,2.15),
                                        (outer,.751,2.141), (inner,.742,2.144)))
        for side in (-1, 1):
            for axle in (-1.47, 1.45):
                g.PushMatrix()
                g.Translatef(side*.86, .33, axle)
                g.Rotatef(-wheel_angle, 1, 0, 0)
                g.Scalef(side, 1, 1)
                if self.vehicle_lists:
                    g.CallList(self.vehicle_lists + WHEEL_LIST_OFFSET)
                else:
                    self.vehicle_wheel()
                g.PopMatrix()
        g.PopMatrix()

    def player_lights(self, dark, brake, signal):
        g = self.gl
        g.PushMatrix()
        g.Translatef(PLAYER_CENTRE + self.lateral, 0, PLAYER_Z)
        g.Rotatef(self.yaw, 0, 1, 0)
        g.Scalef(.94, PLAYER_STYLE.height_scale, .92)
        if dark:
            # Feather the edge and far end of each pool of light on the road.
            g.Enable(GL_BLEND)
            g.DepthMask(0)
            for side in (-1, 1):
                lamp = side*.70
                spread = side * 1.45
                self.textured(self.headlight_beam,
                              ((lamp-.46,.035,-2.16), (lamp+.46,.035,-2.16),
                               (spread+4.5,.035,-24), (spread-4.5,.035,-24)),
                              ((0,0), (1,0), (1,1), (0,1)))
            g.DepthMask(1)
            g.Disable(GL_BLEND)
        for side in (-1, 1):
            if dark:
                lo, hi = sorted((side*.50, side*.82))
                self.box(lo, hi, .56, .65, -2.12, -2.23, (1., .96, .83))
                self.face((1., .22, .12) if brake else (.94, .065, .045),
                          ((side*.38,.718,2.17), (side*.73,.727,2.17),
                           (side*.73,.763,2.156), (side*.38,.751,2.158)))
            if side == signal:
                # Draw the amber strip just ahead of the textured rear fascia.
                self.face((1., .59, .025), ((side*.46,.693,2.194), (side*.81,.704,2.190),
                                             (side*.805,.781,2.161), (side*.46,.768,2.166)))
                self.face((1., .83, .30), ((side*.50,.716,2.189), (side*.78,.725,2.185),
                                            (side*.78,.749,2.175), (side*.50,.740,2.181)))
                lo, hi = sorted((side*.86, side*1.02))
                self.box(lo, hi, .91, .947, -.905, -.96, (1., .66, .065))
        g.PopMatrix()

    def draw_crash_overlay(self):
        g = self.gl
        for matrix in (0x1701, 0x1700):
            g.MatrixMode(matrix)
            g.LoadIdentity()
        g.Disable(GL_DEPTH_TEST)
        g.Disable(GL_FOG)
        g.Enable(GL_BLEND)
        for _ in range(4):
            g.Begin(GL_QUADS)
            for x, y, opacity in ((-1,-1,.75), (1,-1,.75), (.92,-.84,0), (-.92,-.84,0)):
                g.Color4f(.68, .055, .042, opacity)
                g.Vertex3f(x, y, 0)
            g.End()
            g.Rotatef(90, 0, 0, 1)
        g.Disable(GL_BLEND)
        g.Enable(GL_DEPTH_TEST)
        g.Enable(GL_FOG)

    def render(self, width, height, lateral_mm, distance_mm, brake, dt, traffic=(), *,
               crashed=False, dark=False, rain=False, signal=0):
        if min(width, height) < 2:
            return
        g = self.gl
        g.make_current(g.dc, g.context)
        g.resize(width, height)
        distance = distance_mm / 1000
        self.distance = distance if abs(distance-self.distance)>10 else approach(self.distance, distance, dt, 13)
        lateral = road_position(lateral_mm) - PLAYER_CENTRE
        previous = self.lateral
        self.lateral = approach(self.lateral, lateral, dt, 14)
        self.camera_x = approach(self.camera_x, self.lateral * .57, dt, 5)
        self.yaw = approach(self.yaw, max(-4, min(4, -65*(self.lateral-previous))), dt, 7)

        g.ClearColor(.42,.58,.72,1)
        g.Clear(0x4100)
        g.MatrixMode(0x1701)
        g.LoadIdentity()
        g.MatrixMode(0x1700)
        g.LoadIdentity()
        self.draw_sky()
        g.MatrixMode(0x1701)
        g.LoadIdentity()
        near, top = .12, .12 * math.tan(math.radians(26))
        right = top * width / height
        g.Frustum(-right, right, -top, top, near, 210.0)
        g.MatrixMode(0x1700)
        g.LoadIdentity()
        g.Rotatef(9.5, 1, 0, 0)
        g.Translatef(-(PLAYER_CENTRE + self.camera_x), -2.83, 0)
        self.road(self.distance)
        self.scenery(self.distance)
        for car in traffic:
            self.draw_vehicle(car.x, PLAYER_Z - car.gap, car.style, car.wheel_angle,
                              brake=car.stopped_for > 0)
        wheel_angle = math.degrees(self.distance / .33) % 360
        self.draw_vehicle(PLAYER_CENTRE + self.lateral, PLAYER_Z, PLAYER_STYLE_INDEX,
                          wheel_angle, yaw=self.yaw, brake=brake)
        if dark:
            self.draw_weather(True, False)
        if dark or signal:
            self.player_lights(dark, brake, signal)
        if rain:
            self.draw_weather(False, True)
        if crashed:
            self.draw_crash_overlay()
        g.swap(g.dc)

    def draw_weather(self, dark, rain):
        g = self.gl
        g.Disable(GL_DEPTH_TEST)
        g.Disable(GL_FOG)
        g.Enable(GL_BLEND)
        g.BlendFunc(0x0302, 0x0303)
        for mode in (0x1701, 0x1700):
            g.MatrixMode(mode)
            g.PushMatrix()
            g.LoadIdentity()
        if dark:
            g.Color4f(.025, .05, .13, .55)
            g.Begin(GL_QUADS)
            for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                g.Vertex3f(x, y, 0)
            g.End()
        if rain:
            phase = (self.distance * .09 + time.monotonic() * .9) % 1
            g.Color4f(.66, .82, 1, .43)
            g.Begin(GL_LINES)
            for i in range(96):
                x = ((i * 37 % 101) / 50 - 1)
                y = ((i * 53 / 97 - phase) % 1) * 2 - 1
                g.Vertex3f(x, y, 0)
                g.Vertex3f(x - .025, y - .115, 0)
            g.End()
        g.Disable(GL_BLEND)
        g.Enable(GL_DEPTH_TEST)
        g.Enable(GL_FOG)
        for mode in (0x1701, 0x1700):
            g.MatrixMode(mode)
            g.PopMatrix()

    def close(self):
        if self.vehicle_lists:
            self.gl.make_current(self.gl.dc, self.gl.context)
            self.gl.DeleteLists(self.vehicle_lists, WHEEL_LIST_OFFSET + 1)
        self.gl.close()
