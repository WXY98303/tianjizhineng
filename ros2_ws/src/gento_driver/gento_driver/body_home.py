"""Staged return to joint zero. SDK angles in degrees, FK in mm."""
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


SETTLE_S = .5


class HomePath(list):
    """Validated samples with intermediate stops keyed by the next sample index."""

    def __init__(self):
        super().__init__()
        self.stops = {}


def home_stages(origin):
    point = list(origin)
    for remaining in (2/3, 1/3):
        for joint in (3, 2):
            if origin[joint] == 0.:
                continue
            point[joint] = origin[joint] * remaining
            yield f'J{joint+1}', point.copy()
    yield 'zero', [0.] * 6


def plan_home(origin, rates, hardware):
    """Validate the entire return before sending the first stage."""
    model = LunaBodyKinematics()
    limits = home_x_limits(model.forward_with_arm_bases(origin),
                           model.forward_with_arm_bases([0.] * 6))
    path = HomePath()
    start = list(origin)
    for stage, (name, target) in enumerate(home_stages(origin), 1):
        samples = _segment(start, target, rates, hardware, model, limits, stage)
        # Keep the shared boundary once. All segments start and end at rest.
        path.extend(samples[1:] if path else samples)
        if name != 'zero':
            path.stops[len(path)] = (name, model.forward(target))
        duration = (len(path) - 1) / FREQUENCY + len(path.stops) * SETTLE_S
        if len(path) > hardware.robot.max_point or duration + 1 >= hardware.c.timeout:
            raise ValueError(f'Body home exceeds capacity or timeout at stage {stage}')
        start = target
    return path


def _segment(origin, target, rates, hardware, model, limits, stage):
    c = hardware.c
    start = model.forward(origin)
    delta = [b - a for a, b in zip(origin, target)]
    # Peak normalized velocity and acceleration of 10t^3 - 15t^4 + 6t^5.
    duration = 1.
    for q, speed, acc in zip(delta, rates['speed'], rates['acceleration']):
        duration = max(duration, 1.875 * abs(q) / speed,
                       math.sqrt((10 / math.sqrt(3)) * abs(q) / acc))
    for _ in range(4):
        steps = math.ceil(duration * FREQUENCY)
        if steps + 1 > hardware.robot.max_point or steps / FREQUENCY + 1 >= c.timeout:
            raise ValueError(f'Body home exceeds capacity or timeout: {steps + 1} points')
        path = []
        previous = start
        scale = 1.
        for i in range(steps + 1):
            hardware.check_cancel()
            fraction = blend(i / steps)
            point = target.copy() if i == steps else [q + d * fraction for q, d in zip(origin, delta)]
            frames = model.forward_with_arm_bases(point)
            check_home_x(frames, limits, 1e-6, f'stage {stage} point {i}')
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
