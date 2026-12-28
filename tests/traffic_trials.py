"""Repeatable offline drives with quantized board feedback and ultrasonic events."""

import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"dashboard"))
from dashboard import Dashboard
from drive_scene import LATERAL_LIMIT_MM, PLAYER_CENTRE, Traffic, road_position, swept_collision


def run(seed):
    app = Dashboard.__new__(Dashboard)
    app.reset_drive_inputs()
    app.traffic, app.auto_lane = Traffic(random.Random(seed)), PLAYER_CENTRE
    app.board_state, app.crashed = "ready", False
    app.apply_environment(4, 0, 0, 180, 0., 0)
    rng = random.Random(1900 + seed)
    speed = lateral = wheel = command = previous_lateral = 0.
    next_event, events, changes = 300, 0, 0
    dt = .04
    for tick in range(3000):
        now = tick*dt
        x = road_position(lateral)
        if tick % 3 == 0:
            app.state = round(speed), round(lateral), 0, 0
            rate = (app.state[1]-previous_lateral)/.12
            app.lateral_rate = .55*app.lateral_rate + .45*max(-3000., min(3000., rate))
            previous_lateral = app.state[1]
        if tick == next_event:
            events += 1
            app.apply_environment(4, 0, 0, 38, now, events)
            app.service_hazard(now)
            next_event += rng.randint(140, 470)
        else:
            app.apply_environment(4, 0, 0, 180, now, events)
        if tick % 3 == 0:
            previous_target = app.auto_lane
            command, _ = app.plan_auto(now)
            changes += app.auto_lane != previous_target
        wheel += (command-wheel)*dt/.23
        speed += max(-25.2*dt, min(10.8*dt, app.auto_speed-speed))
        side_rate = speed*(wheel if abs(wheel) >= 48 else 0.)/36.
        lateral = max(-LATERAL_LIMIT_MM, min(LATERAL_LIMIT_MM, lateral+side_rate*dt))
        before = [(car, car.gap) for car in app.traffic.cars]
        app.traffic.advance(speed, dt)
        for car, gap in before:
            if swept_collision(x, road_position(lateral), car.x, gap, car.gap):
                raise AssertionError(f"Collision in seed {seed} at {now:.2f} s")
    assert changes > 0 and events > 0
    return events, changes


if __name__ == "__main__":
    results = [run(seed) for seed in range(60)]
    print(f"PASS: {len(results)} simulated runs of 120 s, "
          f"{sum(e for e, _ in results)} proximity events, no collisions")
