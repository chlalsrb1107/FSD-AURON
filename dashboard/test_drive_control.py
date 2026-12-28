import math
import random
import unittest
from unittest.mock import Mock, patch

from dashboard import CabinFrame, Dashboard, SteeringFrame, parse_cabin, parse_kit_io, parse_rpm, parse_weather
from filming import FilmingRun
from drive_scene import (PLAYER_CENTRE, Traffic, TrafficCar, board_lateral, road_position,
                         steering_goal, swept_collision)


def empty_road():
    road = Traffic(random.Random(1))
    for lane in road.lanes:
        lane.cars.clear()
    return road


def dashboard():
    app = Dashboard.__new__(Dashboard)
    app.reset_drive_inputs()
    app.traffic = empty_road()
    app.device, app.send_board = object(), Mock()
    app.state = (45, 0, 0, 0)
    app.last_frame = app.steering_at = 20.
    app.board_state, app.next_control = "ready", 0.
    app.steering_frame = SteeringFrame(23, 2048, 2048, 29, 1, 57600, 1, 0)
    app.crashed = app.center_pending = app.right_pending = False
    app.auto_lane = None
    return app


def attach_test_canvas(app):
    app.viewport, app.instruments, app.scene = Mock(), Mock(), Mock()
    app.viewport.winfo_width.return_value, app.viewport.winfo_height.return_value = 900, 560
    app.instruments.winfo_width.return_value, app.instruments.winfo_height.return_value = 205, 560
    app.view_status, app.sensor_note = Mock(), Mock()
    app.last_render = app.last_road_render = app.fallback = None
    app.live_run_started = False


class SensorTests(unittest.TestCase):
    def test_live_rpm_across_the_entire_needle_travel(self):
        app = dashboard()
        app.device, app.buffer = Mock(), bytearray()
        for kmh in range(81):
            rpm, target = 800 + 65*kmh, 20*kmh
            # The physical needle can still be at the previous target.
            for position in (0, target, 1600):
                sample = f"RPM,{rpm},{position},{target}\n".encode()
                with self.subTest(kmh=kmh, position=position):
                    self.assertEqual(parse_rpm(sample.strip()), rpm)
                    now = 100. + kmh + position/10000
                    app.device.read.return_value = sample
                    with patch("dashboard.time.monotonic", return_value=now):
                        app.read_frames()
                    self.assertEqual((app.rpm, app.rpm_at), (rpm, now))
        for sample in (b"RPM,6001,1600,1600", b"RPM,799,0,0", b"RPM,6000,0,1601",
                       b"RPM,6000,1601,0", b"RPM,6000,0,-1"):
            self.assertIsNone(parse_rpm(sample))
        # Feed the canvas for longer than the stale-data timeout. Keep the
        # timeout itself working when the board genuinely stops reporting RPM.
        attach_test_canvas(app)
        for tick in range(8):
            instant = 200. + tick*.4
            app.device.read.return_value = b"DRV,80,0,15014,0\nRPM,6000,1600,1600\n"
            with patch("dashboard.time.monotonic", return_value=instant):
                app.read_frames()
                app.render(True, True, False, .04)
        def rpm_text():
            return [c.kwargs["text"] for c in app.instruments.create_text.call_args_list
                    if c.args == (188, 368)][-1]
        self.assertEqual(rpm_text(), "6,000")
        with patch("dashboard.time.monotonic", return_value=instant+2.):
            app.render(True, True, False, .04)
        self.assertEqual(rpm_text(), "—")

    def test_new_session_starts_at_centre_and_ignores_pre_reset_frames(self):
        app = dashboard()
        attach_test_canvas(app)
        app.device, app.buffer = Mock(), bytearray()
        app.board_state, app.state = "arming", (0, 0, 0, 0)
        app.device.read.return_value = b"DRV,0,1870,15014,0\n"
        app.read_frames()
        self.assertEqual(app.state, (0, 0, 0, 0))
        app.service_board(app.last_frame)
        app.send_board.assert_called_with(b"RESET")
        app.player_x, app.lateral_rate, app.live_run_started = 7., 600., True
        app.device.read.return_value = b"DRV,0,1870,15014,0\nCTRL,READY\n"
        app.read_frames()
        self.assertEqual((app.board_state, app.state, app.player_x, app.lateral_rate,
                          app.live_run_started), ("ready", (0, 0, 0, 0), PLAYER_CENTRE, 0., False))
        self.assertEqual(PLAYER_CENTRE, app.traffic.lanes[3].x)
        app.render(True, True, False, .04)
        self.assertEqual(app.scene.render.call_args.args[2:4], (0, 0))
        self.assertIn("0.0 m", [call.kwargs["text"] for call in app.instruments.create_text.call_args_list])
        app.device.read.return_value = b"DRV,0,0,0,0\nDRV,4,-6,55,0\n"
        app.read_frames()
        self.assertEqual(app.state, (4, -6, 55, 0))

    def test_board_cabin_frame_and_unavailable_readings(self):
        self.assertEqual(parse_cabin(b"CAB,-99,-1,0,0"), (None, None, 0, 0))
        self.assertEqual(parse_cabin(b"CAB,29,2,1,57"), (29, 2, 1, 57))
        for bad in (b"CAB,400,2,1,30", b"CAB,20,-2,0,0", b"CAB,20,3,3,0", b"CAB,20,3,0,101"):
            self.assertIsNone(parse_cabin(bad))
        self.assertEqual(parse_rpm(b"RPM,3400,100,540"), 3400)
        self.assertIsNone(parse_rpm(b"RPM,800,-1,0"))
        app = dashboard()
        app.device, app.buffer = Mock(), bytearray()
        app.device.read.return_value = b"CAB,-99,-1,0,0\nRPM,800,0,0\n"
        app.read_frames()
        self.assertEqual(app.rpm, 800)
        self.assertEqual(app.cabin, (None, None, 0, 0))
        app.restart_lcd()
        app.send_board.assert_called_once_with(b"LCDINIT")

    def test_stationary_close_and_counter_reset_do_not_brake_the_lead(self):
        app = dashboard()
        app.state = (0, 0, 0, 0)
        app.apply_environment(4, 0, 0, 38, 20., 8)
        app.service_hazard(20.)
        app.state = (45, 0, 0, 0)
        app.apply_environment(4, 0, 0, 38, 20.2, 8)
        app.apply_environment(4, 0, 0, 180, 20.4, 0)
        app.service_hazard(20.4)
        self.assertFalse(any(c.stopped_for for c in app.traffic.cars))
        app.apply_environment(4, 0, 0, 38, 20.6, 1)
        app.service_hazard(20.6)
        self.assertEqual(sum(c.stopped_for > 0 for c in app.traffic.cars), 1)

    def test_filming_cannot_take_over_a_live_or_opening_port(self):
        app = dashboard()
        app.start_filming()
        self.assertIsNone(app.filming)
        app.device = None
        app.connection_attempt = object()
        app.start_filming()
        self.assertIsNone(app.filming)
        app.send_board.assert_not_called()

    @patch("dashboard.play_crash_buzzer")
    def test_filming_weather_evasion_and_manual_impact(self, buzzer):
        for dt in (.024, .05, .1):
            app = dashboard()
            app.device = app.auto_lane = app.board_state = None
            app.state = (0, 0, 0, 0)
            app.root = app.status = Mock()
            app.filming = FilmingRun()
            app.demo_since = 10.
            app.traffic, app.player_x = app.filming.traffic, PLAYER_CENTRE
            app.live_run_started = False
            samples, x_at_approach = set(), None
            for tick in range(int(55/dt)):
                now = 10. + tick*dt
                app.cabin = CabinFrame(*app.filming.advance(app, now, dt))
                app.advance_traffic(False, True, dt)
                samples.add((app.filming.phase, app.rain, app.dark, app.cabin.wiper))
                if app.state[3] and app.filming.phase == "manual":
                    self.assertEqual(app.cabin.pwm, 0)
                if app.filming.phase == "auto" and app.filming.close and x_at_approach is None:
                    x_at_approach = app.player_x
                if app.filming.phase == "auto" and 25 < app.filming.elapsed < 26:
                    self.assertGreater(abs(app.player_x-x_at_approach), 2.5)
                if app.crashed:
                    break
            self.assertIn(("manual", True, False, 0), samples)
            self.assertIn(("manual", True, False, 1), samples)
            self.assertIn(("auto", True, True, 2), samples)
            self.assertIn(("auto", False, False, 0), samples)
            self.assertEqual(app.filming.events, 2)
            self.assertTrue(app.crashed)
            self.assertEqual((app.filming.phase, app.state[0], app.cabin.pwm), ("impact", 0, 0))
            self.assertGreaterEqual(app.impact_speed, 50)
            app.send_board.assert_not_called()
        self.assertEqual(buzzer.call_count, 3)

    def test_board_indicator_and_stale_frames(self):
        app = dashboard()
        self.assertIsNone(parse_kit_io(b"IO,2,1"))
        self.assertIsNone(parse_kit_io(b"IO,1,99"))
        for direction in (-1, 0, 1):
            app.device = Mock()
            app.buffer = bytearray()
            app.device.read.return_value = f"IO,{direction},2\n".encode()
            app.read_frames()
            self.assertEqual(app.rh_status, 2)
            self.assertEqual(app.vehicle_signal(app.io_at, True, False), direction)
            self.assertEqual(app.vehicle_signal(app.io_at+1, True, False), 0)

    def test_breath_rise_and_sensor_loss(self):
        app = dashboard()
        for i, (rh, wet) in enumerate(((42, False), (47, False), (48, True),
                                       (45, True), (44, False))):
            app.apply_environment(3, rh, 1800, 0, 20.+i*2.1)
            self.assertEqual(app.rain, wet)
        app.apply_environment(3, 60, 1100, 0, 33.)
        self.assertTrue(app.rain and app.dark)
        app.apply_environment(0, 60, 0, 0, 36., 0, 1)
        self.assertFalse(app.rain or app.dark)

    def test_weather_decode_and_modes(self):
        self.assertIsNone(parse_weather(b"WX,7,101,512,37,5,1"))
        sample = parse_weather(b"WX,7,76,512,37,5,1")
        for lane in (None, PLAYER_CENTRE):
            app = dashboard()
            app.auto_lane = lane
            app.apply_environment(*sample[:4], 20., sample.events, sample.raining)
            self.assertTrue(app.rain)
            self.assertTrue(app.dark)
            app.service_hazard(20.)
            self.assertEqual(sum(c.stopped_for > 0 for c in app.traffic.cars), 1)
            self.assertEqual(app.auto_lane, lane)
            app.service_board(20.)
            cmd = app.send_board.call_args.args[0]
            if lane is None:
                self.assertEqual(cmd, b"RUN\nMANUAL")
            else:
                self.assertIn(b"\nAUTO,", cmd)
            app.apply_environment(2, 76, 2500, 0, 20.2, 5, 0)
            self.assertFalse(app.rain)
            self.assertIsNone(app.range_mm)

    def test_strict_threshold_and_latched_events(self):
        app = dashboard()
        for mm in (0, 50, 51):
            app.apply_environment(7, 55, 2000, mm, 20., 10, 0)
            self.assertFalse(app.lead_brake_pending)
        app.apply_environment(7, 55, 2000, 49, 20.1, 11, 0)
        app.service_hazard(20.1)
        app.apply_environment(7, 55, 2000, 38, 20.2, 11, 0)
        self.assertFalse(app.lead_brake_pending)
        # The board also reports a short close approach between Bluetooth samples.
        app.apply_environment(7, 55, 2000, 180, 20.4, 12, 0)
        self.assertTrue(app.lead_brake_pending)

    def test_collision_footprint_and_nearest_lead(self):
        road = empty_road()
        lane = road.lanes[3]
        lane.cars = [lane.new_car(g) for g in (-2, 13, 55)]
        self.assertIs(road.brake_lead(lane.x), lane.cars[1])
        self.assertTrue(swept_collision(lane.x, lane.x, lane.x, 6, -6))
        self.assertFalse(swept_collision(lane.x+3.5, lane.x+3.5, lane.x, 6, -6))


class AutomaticTests(unittest.TestCase):
    def simulate_interrupted_merge(self, direction, gap, boxed=False, side_speed=42.):
        app = dashboard()
        road = app.traffic
        road.warmup = False
        source, dest = road.lanes[3], road.lanes[3+direction]
        dest.speed_kmh = side_speed
        dest.cars = [TrafficCar(dest.x, gap, 0, speed_kmh=side_speed)]
        if boxed:
            source.cars = [TrafficCar(source.x, 38., 0, stopped_for=10.)]
            other = road.lanes[3-direction]
            other.cars = [TrafficCar(other.x, 2., 0, speed_kmh=40.)]
        # The original failure had the adjacent car 1 m behind and only
        # 0.23 m of lateral clearance. Use the production planner and hit test.
        lateral = board_lateral(dest.x - direction*2.05)
        speed, rate, dt = 65., direction*600., .03
        wheel = rate*36./speed
        app.auto_lane = dest.x
        for tick in range(140):
            x = road_position(lateral)
            if tick % 4 == 0:
                app.state = (round(speed), round(lateral), 0, 0)
                app.lateral_rate = rate
                goal, turn = app.plan_auto(20.+tick*dt)
                if not tick:
                    self.assertLess(goal*direction, 0, "must steer away from the occupied side")
                    if boxed:
                        self.assertLess(app.auto_speed, 65)
                    else:
                        self.assertEqual((app.auto_lane, app.auto_speed, turn),
                                         (source.x, 65, -direction))
            wheel += (goal-wheel)*dt/.23
            speed += max(-25.2*dt, min(10.8*dt, app.auto_speed-speed))
            rate = speed*(wheel if abs(wheel) >= 48 else 0.)/36.
            lateral += rate*dt
            before = [(c, c.gap) for c in road.cars]
            road.advance(speed, dt)
            for car, previous_gap in before:
                self.assertFalse(swept_collision(x, road_position(lateral), car.x,
                                                 previous_gap, car.gap), (tick, car.x, car.gap))

    def test_side_by_side_vehicle_aborts_merge_in_both_directions(self):
        for direction in (-1, 1):
            for gap in (-1., 1.):
                for side_speed in (42., 65.):
                    with self.subTest(direction=direction, gap=gap, side_speed=side_speed):
                        self.simulate_interrupted_merge(direction, gap, side_speed=side_speed)

    def test_blocked_return_lane_brakes_during_interrupted_merge(self):
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                self.simulate_interrupted_merge(direction, -1., boxed=True)

    def test_no_exit_mid_merge_stops_and_recentres_when_space_reopens(self):
        road = empty_road()
        x = PLAYER_CENTRE + 1.45
        for lane in road.lanes:
            lane.cars = [TrafficCar(lane.x, 6.5, 0, stopped_for=10.)]
        aim, requested = road.plan(x, road.lanes[4].x, 10., lateral_rate=60.)
        self.assertEqual(requested, 0)
        # Whether the stop held x or aimed at a lane, a fresh safe route
        # must use an actual lane centre once the traffic moves away.
        for lane in road.lanes:
            lane.cars.clear()
        aim, requested = road.plan(x, aim, 0., lateral_rate=0.)
        self.assertIn(aim, [lane.x for lane in road.lanes])
        self.assertEqual(requested, 65)

    def test_keep_cruise_through_a_clear_merge_even_in_rain(self):
        app = dashboard()
        app.auto_lane = PLAYER_CENTRE
        app.state = (65, 0, 0, 0)
        app.apply_environment(3, 79, 800, 0, 20., 0, 1)
        lane = app.traffic.lanes[3]
        lane.cars = [TrafficCar(lane.x, 44., 0, speed_kmh=0.)]
        app.traffic.lanes[4].cars = [app.traffic.lanes[4].new_car(3.)]
        self.assertLess(app.traffic.following_limit(lane, 65), 65)
        goal, turn = app.plan_auto(20.)
        self.assertEqual((app.auto_lane, app.auto_speed, turn), (app.traffic.lanes[2].x, 65, -1))
        self.assertLess(goal, 0)
        app.state, app.lateral_rate = (65, -100, 0, 0), -450.
        self.assertEqual(app.plan_auto(20.15)[1], -1)
        self.assertEqual(app.auto_speed, 65)

    def test_side_gap_must_stay_open_until_clear(self):
        road = empty_road()
        lane = road.lanes[0]
        lane.cars = [TrafficCar(lane.x, 37., 0, speed_kmh=0.)]
        road.lanes[1].cars = [TrafficCar(road.lanes[1].x, 27., 0, speed_kmh=35.)]
        target, speed = road.plan(lane.x, lane.x, 65)
        self.assertEqual(target, lane.x)
        self.assertLess(speed, 65)
        road.lanes[1].cars.clear()
        self.assertEqual(road.plan(lane.x, lane.x, 65), (road.lanes[1].x, 65))

    def test_new_stop_during_merge_triggers_another_clear_lane(self):
        road = empty_road()
        lane = road.lanes[3]
        lane.cars = [TrafficCar(lane.x, 48., 0, speed_kmh=0.)]
        road.lanes[2].cars = [TrafficCar(road.lanes[2].x, 0., 0, speed_kmh=65.)]
        target, speed = road.plan(lane.x-.55, lane.x, 65, lateral_rate=250.)
        self.assertEqual((target, speed), (road.lanes[4].x, 65))

    def test_blocked_stop_resume_and_manual_override(self):
        app = dashboard()
        app.auto_lane = PLAYER_CENTRE
        for lane in app.traffic.lanes:
            lane.cars = [TrafficCar(lane.x, 6., 0, speed_kmh=0.)]
        app.service_board(20.)
        self.assertEqual(app.send_board.call_args.args[0], b"RUN\nAUTO,0,0,0")
        app.traffic = empty_road()
        app.service_board(20.15)
        self.assertEqual(app.send_board.call_args.args[0], b"RUN\nAUTO,0,65,0")
        app.state = (40, 0, 0, 1)
        app.service_board(20.3)
        self.assertEqual(app.send_board.call_args.args[0], b"RUN\nMANUAL")

    def test_steering_sign_return_and_clear_side(self):
        road = empty_road()
        road.lanes[3].cars = [TrafficCar(PLAYER_CENTRE, 29., 0, speed_kmh=0.)]
        road.lanes[4].cars = [TrafficCar(road.lanes[4].x, 4., 0, speed_kmh=0.)]
        target, speed = road.plan(PLAYER_CENTRE, PLAYER_CENTRE, 55)
        self.assertEqual(target, road.lanes[2].x)
        self.assertLess(steering_goal(target, 0, 0, speed), 0)
        self.assertGreater(steering_goal(road.lanes[4].x, 0, 0, speed), 0)
        self.assertEqual(steering_goal(road_position(80), 80, 0, speed), 0)

    def test_board_link_loss_cancels_automatic_mode(self):
        app = dashboard()
        app.auto_lane, app.auto_speed = PLAYER_CENTRE, 55
        app.device = Mock()
        app.buffer = bytearray()
        app.device.read.return_value = b"CTRL,LINK_LOST\n"
        app.read_frames()
        self.assertEqual(app.board_state, "lost")
        self.assertIsNone(app.auto_lane)
        self.assertIsNone(app.auto_speed)

    def test_enough_room_when_a_moving_lead_stops_instantly(self):
        road = empty_road()
        lane = road.lanes[0]
        lane.cars = [TrafficCar(lane.x, 18.5, 0, speed_kmh=46)]
        road.lanes[1].cars = [road.lanes[1].new_car(1.)]
        target, kmh = road.plan(lane.x, lane.x, 47)
        self.assertEqual(target, lane.x)
        speed = kmh / 3.6
        self.assertLessEqual(.75*speed + speed**2/12 + 7.15, 18.5)

    def test_repeated_driving_with_physical_feedback(self):
        for seed in range(12):
            road = Traffic(random.Random(seed))
            speed = lateral = rate = wheel = goal = requested = 0.
            target, dt = PLAYER_CENTRE, .05
            changes = 0
            for tick in range(2400):
                x = road_position(lateral)
                if tick in (610, 1200, 1740):
                    road.brake_lead(x, speed)
                if tick % 3 == 0:
                    previous = target
                    target, requested = road.plan(x, target, speed)
                    changes += target != previous
                    goal = steering_goal(target, lateral, rate, speed)
                # Integrate board acceleration, encoder feedback and its calibrated deadband.
                wheel += (goal-wheel) * dt/.23
                speed += min(10.8*dt, max(-25.2*dt, requested-speed))
                rate = speed / 3.6 * (wheel if abs(wheel) >= 48 else 0.) / 10.
                lateral = min(3500., max(-3500., lateral + dt*rate))
                cars = [(car, car.gap) for car in road.cars]
                road.advance(speed, dt)
                for car, gap in cars:
                    self.assertFalse(swept_collision(x, road_position(lateral), car.x, gap, car.gap),
                                     (seed, tick, speed, x, target, car.x, gap))
            self.assertGreater(changes, 1, seed)
            self.assertTrue(math.isfinite(lateral))


if __name__ == "__main__":
    unittest.main()
