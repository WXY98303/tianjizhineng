"""Offline Cartesian interpolation and sequential IK, sampled at 50 Hz."""
import ctypes
import math
from types import SimpleNamespace

from .conversions import pose_matrix, quaternion

FREQUENCY = 50
IK_INTERVALS = 100
MAX_IK_STEP_DEG = 2.0  # Checked on both the IK grid and the 50 Hz playback path.


def interpolate(start, goal, fraction):
    """Linear position and shortest-arc quaternion SLERP, in SDK units."""
    a, b = quaternion(start), quaternion(goal)
    dot = sum(x*y for x, y in zip(a, b))
    if dot < 0:
        b, dot = [-x for x in b], -dot
    angle = math.acos(min(1., max(-1., dot)))
    if angle < 1e-6:
        q = [(1-fraction)*x + fraction*y for x, y in zip(a, b)]
    else:
        q = [(math.sin((1-fraction)*angle)*x + math.sin(fraction*angle)*y) / math.sin(angle)
             for x, y in zip(a, b)]
    norm = math.sqrt(sum(x*x for x in q))
    position = [(1-fraction)*start[i][3] + fraction*goal[i][3] for i in range(3)]
    pose = SimpleNamespace(position=SimpleNamespace(**dict(zip('xyz', position))),
                           orientation=SimpleNamespace(**dict(zip('xyzw', [x/norm for x in q]))))
    return pose_matrix(pose, 1.)


class CartesianPlanLimit(ValueError):
    """Offline sampling would exceed the point budget or execution deadline."""


class RateExceeded(ValueError):
    def __init__(self, arm, point, kind, values, limit, phase='path'):
        limits = list(limit) if isinstance(limit, (tuple, list)) else [limit]*len(values)
        joint = max(range(len(values)), key=lambda i: abs(values[i])/limits[i])
        limit = limits[joint]
        unit = {'ik_jump': 'deg', 'joint_speed': 'deg/s', 'joint_acceleration': 'deg/s^2'}[kind]
        self.details = {
            'arm': 'left' if arm == 0 else 'right', 'arm_id': arm,
            'joint': joint + 1, 'point_index': point, 'constraint': kind,
            'value': values[joint], 'magnitude': abs(values[joint]),
            'limit': limit, 'unit': unit, 'phase': phase,
        }
        if kind == 'ik_jump':
            # Scene uses this prefix to distinguish an IK rejection from a device fault.
            super().__init__(f'arm{arm} Cartesian IK jump at point {point}: '
                             f'max joint step {abs(values[joint]):.3f} deg, '
                             f'limit {limit:.3f} deg, joint{joint+1}')
            return
        super().__init__(f'arm{arm} joint{joint+1} Cartesian {kind} exceeded at point {point} '
                         f'({phase}): {values[joint]:.6g} {unit}, limit={limit:.6g} {unit}')


def prepare_cartesian(engine, starts, poses, goals, *, max_attempts=6):
    c = engine.c
    duration = IK_INTERVALS / FREQUENCY
    moving = []
    for arm, (start, goal) in enumerate(zip(poses, goals)):
        distance = math.sqrt(sum((start[i][3]-goal[i][3])**2 for i in range(3))) * c.sdk_length_to_m
        dot = abs(sum(x*y for x, y in zip(quaternion(start), quaternion(goal))))
        angle = 2*math.acos(min(1., dot))
        # Hold unchanged arms at the measured joints, without invoking redundant IK.
        if distance <= 1e-5 and angle <= 1e-4:
            continue
        moving.append(arm)
        duration = max(duration, 1.875*distance/c.cartesian_speed,
                       1.875*angle/c.cartesian_angular_speed)
    if not moving:
        return [list(q) for q in starts], {}, {'planned_duration_s': 0., 'retime_count': 0, 'target_hz': FREQUENCY}
    controller_limits = engine.read_cartesian_rate_limits(moving)
    retime_events = []
    knots = None
    for attempt in range(max_attempts):
        engine.check_cancel()
        steps = math.ceil(duration*FREQUENCY)
        points = steps + 1
        required = points / FREQUENCY + 1.
        if points > engine.robot.max_point or required >= c.timeout:
            raise CartesianPlanLimit(
                'Cartesian trajectory exceeds SDK capacity or motion timeout: '
                f'points={points}, max_points={engine.robot.max_point}, '
                f'planned_s={steps/FREQUENCY:.3f}, required_with_margin_s={required:.3f}, '
                f'timeout_s={c.timeout}, retime_count={attempt}')
        if knots is None:
            knots = _solve_grid(engine, starts, poses, goals, moving)
        try:
            targets, plans, peaks = _sample(engine, knots, moving, steps)
            if steps != IK_INTERVALS:
                _verify_interpolation(engine, starts, poses, goals, moving, plans, steps)
            return targets, plans, {'planned_duration_s': steps/FREQUENCY,
                                    'retime_count': attempt, 'target_hz': FREQUENCY, 'ik_intervals': IK_INTERVALS,
                                    'retime_events': retime_events, 'peaks': peaks,
                                    'controller_limits': controller_limits}
        except RateExceeded as exc:
            retry = attempt + 1 < max_attempts
            event = {**exc.details, 'attempt': attempt + 1,
                     'duration_s': steps/FREQUENCY, 'will_retry': retry}
            if retry:
                event['next_duration_s'] = math.ceil(steps*exc.time_scale)/FREQUENCY
            retime_events.append(event)
            if engine.on_retime is not None:
                engine.on_retime(event)
            if not retry:
                raise
            duration = event['next_duration_s']


def _solve_grid(engine, starts, poses, goals, moving):
    """Solve once per line, using only accepted IK knots as references."""
    c = engine.c
    steps = IK_INTERVALS
    previous = [list(q) for q in starts]
    knots = [previous]
    for index in range(1, steps+1):
        engine.check_cancel()
        t = index/steps
        s = t*t*t*(10 + t*(-15 + 6*t))
        matrices = [interpolate(a, b, s) for a, b in zip(poses, goals)]
        try:
            solved = engine.solve(matrices, previous, moving=moving)
        except ValueError as exc:
            positions={a:[round(matrices[a][i][3]*c.sdk_length_to_m,6) for i in range(3)] for a in moving}
            raise ValueError(f'Cartesian IK point {index}/{steps}, path={s*100:.3f}%, TCP_m={positions}: {exc}') from exc
        for arm in moving:
            q = solved[arm]
            engine.h.validate_target(starts[arm], q, engine.limits[arm])
            delta = [x-y for x, y in zip(q, previous[arm])]
            if max(map(abs, delta)) > MAX_IK_STEP_DEG:
                # Slower playback cannot repair a discontinuous IK branch.
                raise RateExceeded(arm, index, 'ik_jump', delta, MAX_IK_STEP_DEG)
        knots.append(solved)
        previous = solved
    return knots


def _verify_interpolation(engine, starts, poses, goals, moving, plans, steps):
    """Validate intermediate joint samples against the commanded TCP poses."""
    for index in range(1, steps):
        engine.check_cancel()
        if index * IK_INTERVALS % steps == 0:
            continue  # Grid points already passed the driver's IK residual checks.
        joints = list(starts)
        for arm in moving:
            joints[arm] = list(plans[arm][0][index*7:(index+1)*7])
        matrices = engine.rpc('fk', {'joints': joints})
        t = index / steps
        fraction = t*t*t*(10 + t*(-15 + 6*t))
        for arm in moving:
            desired = interpolate(poses[arm], goals[arm], fraction)
            actual = matrices[arm]
            distance = math.sqrt(sum((actual[i][3]-desired[i][3])**2 for i in range(3)))
            rotation = max(abs(actual[i][j]-desired[i][j]) for i in range(3) for j in range(3))
            if not (distance * engine.c.sdk_length_to_m <= .0001 and rotation <= .001):
                raise ValueError(f'arm{arm} Cartesian IK interpolation residual too large at point {index}/{steps}')


def _sample(engine, knots, moving, steps):
    starts = knots[0]
    peak_rates = {}

    def record(arm, point, kind, values, limit, phase='path'):
        candidate = RateExceeded(arm, point, kind, values, limit, phase)
        ratio = candidate.details['magnitude']/candidate.details['limit']
        if (kind not in peak_rates or
                ratio > peak_rates[kind].details['magnitude']/peak_rates[kind].details['limit']):
            peak_rates[kind] = candidate

    paths = [[list(q)] for q in starts]
    previous = [list(q) for q in starts]
    velocities = [[0.]*7 for _ in starts]
    for index in range(1, steps+1):
        engine.check_cancel()
        left, remainder = divmod(index * IK_INTERVALS, steps)
        solved = list(knots[left])
        for arm in moving:
            q = solved[arm]
            if remainder:
                q = [a + (b-a) * (remainder/steps) for a,b in zip(q, knots[left+1][arm])]
                solved[arm] = q
            engine.h.validate_target(starts[arm], q, engine.limits[arm])
            delta = [x-y for x, y in zip(q, previous[arm])]
            if max(map(abs, delta)) > MAX_IK_STEP_DEG:
                raise ValueError(f'arm{arm} Cartesian IK jump at playback point {index}')
            velocity = [x*FREQUENCY for x in delta]
            acceleration = [(x-y)*FREQUENCY for x, y in zip(velocity, velocities[arm])]
            record(arm, index, 'joint_speed', velocity, engine.cartesian_rate_limits[arm]['speed'])
            record(arm, index, 'joint_acceleration', acceleration, engine.cartesian_rate_limits[arm]['acceleration'])
            paths[arm].append(q)
            velocities[arm] = velocity
        previous = solved
    for arm in moving:
        deceleration = [-v*FREQUENCY for v in velocities[arm]]
        record(arm, steps+1, 'joint_acceleration', deceleration,
               engine.cartesian_rate_limits[arm]['acceleration'], phase='terminal_stop')
    peaks = {kind: peak.details.copy() for kind, peak in peak_rates.items()}
    scales = {kind: peak.details['magnitude']/peak.details['limit']
              for kind, peak in peak_rates.items()}
    scales['joint_acceleration'] = math.sqrt(scales['joint_acceleration'])
    limiting = max(scales, key=scales.get)
    if scales[limiting] > 1.:
        failure = peak_rates[limiting]
        # Uniform time scaling reduces speed by k and acceleration by k^2.
        # Recheck every playback sample after changing the time grid.
        failure.time_scale = scales[limiting] * 1.02
        failure.details = {**failure.details, 'time_scale': failure.time_scale, 'peaks': peaks}
        raise failure
    plans = {}
    for arm in moving:
        flat = [x for q in paths[arm] for x in q]
        plans[arm] = ((ctypes.c_double * len(flat))(*flat), len(paths[arm]))
    return previous, plans, peaks
