"""Trapezoidal velocity profiles: every actuator accelerates, cruises and brakes."""

import numpy as np


def move_time(distance, speed, accel):
    """Seconds to travel `distance` from rest to rest."""
    d = abs(float(distance))
    if d * accel >= speed * speed:
        return d / speed + speed / accel
    return 2.0 * np.sqrt(d / accel)


def time_at(s, distance, speed, accel):
    """When a rest-to-rest move of length `distance` has covered `s`."""
    total = move_time(distance, speed, accel)
    s = min(max(float(s), 0.0), distance)
    ramp = min(speed * speed / (2 * accel), distance / 2)
    if s <= ramp:
        return float(np.sqrt(2 * s / accel))
    if s >= distance - ramp:
        return float(total - np.sqrt(2 * (distance - s) / accel))
    return float(speed / accel + (s - ramp) / speed)


def keyframes(distance, speed, accel, step):
    """[(seconds, distance)] along one move, dense enough to replay and to check for contact."""
    if distance < 1e-9:
        return []
    ramp = min(speed * speed / (2 * accel), distance / 2)
    marks = set(np.linspace(0, distance, max(int(np.ceil(distance / step)), 1) + 1))
    marks |= {ramp / 4, ramp, distance - ramp, distance - ramp / 4}
    return [(time_at(s, distance, speed, accel), float(s)) for s in sorted(marks) if s > 1e-9]
