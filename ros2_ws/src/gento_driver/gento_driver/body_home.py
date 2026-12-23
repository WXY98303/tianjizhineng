"""Synchronized return to joint zero. SDK angles in degrees, FK in mm."""
import math

from .body_cartesian import FREQUENCY, blend
from .body_kinematics import LunaBodyKinematics


def frame_x(body, bases):
    values = (body[0][3], bases[0][0][3], bases[1][0][3])
    if not all(math.isfinite(x) for x in values):
        raise ValueError('Nonfinite body home FK')
    return values


def home_x_limits(start, end):
    return tuple((min(a, b), max(a, b)) for a, b in zip(frame_x(*start), frame_x(*end)))


def check_home_x(frames, limits, tolerance_mm, sample):
    for name, x, (low, high) in zip(('BD_J6', 'left_base', 'right_base'), frame_x(*frames), limits):
        if not low - tolerance_mm <= x <= high + tolerance_mm:
            direction = 'forward' if x > high else 'backward'
            raise ValueError(f'Body home {name} {direction} excursion at {sample}: '
                             f'x={x:.6f} mm, range=[{low:.6f}, {high:.6f}] mm, '
                             f'tolerance={tolerance_mm:g} mm')


def plan_home(origin, rates, hardware):
    """Time-scale one quintic progress curve for all axes, then check every sample."""
    c = hardware.c
    model = LunaBodyKinematics()
    start = model.forward_with_arm_bases(origin)
    end = model.forward_with_arm_bases([0.] * 6)
    limits = home_x_limits(start, end)
    # Peak normalized velocity and acceleration of 10t^3 - 15t^4 + 6t^5.
    duration = 1.
    for q, speed, acc in zip(origin, rates['speed'], rates['acceleration']):
        duration = max(duration, 1.875 * abs(q) / speed,
                       math.sqrt((10 / math.sqrt(3)) * abs(q) / acc))
    for _ in range(4):
        steps = math.ceil(duration * FREQUENCY)
        if steps + 1 > hardware.robot.max_point or steps / FREQUENCY + 1 >= c.timeout:
            raise ValueError(f'Body home exceeds capacity or timeout: {steps + 1} points')
        path = []
        previous = start[0]
        scale = 1.
        for i in range(steps + 1):
            hardware.check_cancel()
            remaining = 1. - blend(i / steps)
            point = [q * remaining for q in origin]
            frames = model.forward_with_arm_bases(point)
            check_home_x(frames, limits, 1e-6, i)
            body = frames[0]
            distance_m = math.dist([row[3] for row in body[:3]],
                                   [row[3] for row in previous[:3]]) / 1000.
            # trace(previous.R^T @ body.R) = 1 + 2 cos(angle)
            trace = sum(a * b for u, v in zip(previous[:3], body[:3])
                        for a, b in zip(u[:3], v[:3]))
            angle = math.acos(max(-1., min(1., (trace - 1.) / 2.)))
            scale = max(scale, distance_m * FREQUENCY / c.body_cartesian_speed,
                        angle * FREQUENCY / c.body_cartesian_angular_speed)
            previous = body
            path.append(point)
        if scale <= 1.:
            return path
        duration = (steps / FREQUENCY) * scale * 1.02
    raise ValueError('Body home cannot satisfy torso speed limits')
