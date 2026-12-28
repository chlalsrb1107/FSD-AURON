"""Repeatable dashboard demonstration. All inputs in this run are simulated."""

import random

from drive_scene import Traffic, road_position


class FilmingRun:
    def __init__(self):
        self.traffic = Traffic(random.Random(14))
        self.elapsed = 0.
        self.phase = "manual"
        self.manual_speed = 0.
        self.events = 0
        self.close = False
        self.pwm_started = None
        self.caption = "수동 가속"

    def manual_signal(self):
        return int(self.phase == "manual" and 1.3 <= self.elapsed < 3.4 and self.elapsed % .54 < .36)

    def advance(self, app, now, dt):
        self.elapsed += dt
        t = self.elapsed
        if self.phase == "manual" and t >= 12 and app.state[0] == 0:
            app.enable_auto()
            self.phase = "auto"
        if (self.phase == "auto" and t >= 38 and app.auto_lane is not None
                and abs(road_position(app.state[1]) - app.auto_lane) < .25):
            app.enable_manual()
            self.phase = "impact"
            self.manual_speed = app.state[0]

        rh = 44 if t < 3.4 or t >= 29 else 86 if t >= 17 else 74
        dark = 7.5 <= t < 29
        close = 22 <= t < 23.5 or self.phase == "impact"
        if close and not self.close:
            self.events += 1
        self.close = close
        app.apply_environment(7, rh, 850 if dark else 2300, 38 if close else 180, now, self.events)
        app.service_hazard(now, simulated=True)

        if self.phase == "auto":
            app.advance_demo(now, dt)
        else:
            limit = 55 if self.phase == "impact" or t < 8 else 0
            change = limit - self.manual_speed
            self.manual_speed += min(10.8 * dt, max(-25.2 * dt, change))
            speed = round(self.manual_speed)
            _, lateral, distance, _ = app.state
            app.state = speed, lateral, distance + round(self.manual_speed * dt * 1000 / 3.6), change < -1
            app.lateral_rate = 0.

        manual_wiper = int(5.7 <= t < 10)
        wiper = (2 if rh >= 85 else 1) if self.phase == "auto" and app.rain else manual_wiper
        temp = 28 if t < 29 else 22
        fan = (2 if temp >= 26 else 0) if self.phase == "auto" else 1
        if self.phase == "impact":
            self.caption = "수동 · 앞차 급정지 · 직진 시 충돌"
        elif self.phase == "auto":
            if 22 <= t < 28:
                self.caption = "자동 · 초음파 3.8 cm · 앞차 급정지와 회피"
            elif app.rain:
                self.caption = "자동 · 빗길 와이퍼와 조향"
            else:
                self.caption = "자동 · 차선 변경과 방향지시등"
        elif t >= 8:
            self.caption = "수동 · 야간 전조등 · 정차 후 자동 전환"
        elif t >= 5.7:
            self.caption = "수동 · SW4로 와이퍼 켜기"
        elif app.rain:
            self.caption = "수동 · 빗길 · 와이퍼 꺼짐"
        elif t >= 1.3:
            self.caption = "수동 · 가속과 오른쪽 방향지시등"
        speed, _, _, brake = app.state
        if not speed or brake:
            self.pwm_started = None
            duty = 0
        else:
            if self.pwm_started is None:
                self.pwm_started = t
            powered = self.phase != "auto" or (0 < speed <= app.auto_speed)
            duty = max(57 if powered else 0, speed * 100 / 80)
            duty = round(duty * min(1., (t - self.pwm_started) / .25))
        return temp, fan, wiper, duty
