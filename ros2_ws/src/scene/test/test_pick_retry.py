import json
import math
from types import SimpleNamespace as NS

import pytest
from scene.pick_retry import RepeatedPickGuard
from test_a2 import make_scene, payload


def pose(x=0., degrees=0., sign=1):
    h = math.radians(degrees) / 2
    return ((x, 0., 0.), (0., 0., sign*math.sin(h), sign*math.cos(h)))


def test_only_completed_attempts_are_counted():
    guard = RepeatedPickGuard()
    first = guard.record('idle', '无遮挡背面', pose())
    guard.begin(first)
    assert guard.count == 0
    guard.complete(.02, 10.)
    guard.complete(.02, 10.)
    assert guard.count == 1
    second = guard.record('idle', '有遮挡背面', pose(.01, 5., -1))
    guard.begin(second)
    guard.complete(.02, 10.)
    assert guard.count == 2
    # A replaced pending plan was never executed to completion.
    guard.begin(guard.record('idle', '无遮挡背面', pose(.10)))
    guard.begin(second)
    assert guard.count == 2
    guard.complete(.02, 10.)
    assert guard.count == 3


@pytest.mark.parametrize('phase,label,p,match', [
    ('idle', '无遮挡背面', pose(.02, 10.), True),
    ('idle', '无遮挡背面', pose(.020001), False),
    ('idle', '无遮挡背面', pose(0., 10.001), False),
    ('awaiting_second_target', '无遮挡背面', pose(), False),
    ('idle', '无遮挡正面', pose(), False),
])
def test_pose_match_boundaries_and_scope(phase, label, p, match):
    guard = RepeatedPickGuard()
    guard.begin(guard.record('idle', '无遮挡背面', pose()))
    guard.complete(.02, 10.)
    record = guard.record(phase, label, p)
    assert guard.matches(record, .02, 10.) == match
    if not match:
        guard.begin(record)
        guard.complete(.02, 10.)
        assert guard.count == 1


@pytest.mark.parametrize('flow', ['A2', 'A3'])
@pytest.mark.parametrize('second', [False, True])
@pytest.mark.parametrize('label', ['无遮挡正面', '无遮挡背面'])
def test_third_repeat_sends_no_without_motion_or_losing_holds(monkeypatch, flow, second, label):
    node, s, sent, reports = make_scene(monkeypatch, 'left', second=second)
    s.grasp_process = 'grasp'
    s.workpiece_range = dict(x_min=.46, x_max=.94, y_min=-.25, y_max=.25)
    data = json.loads(payload('left', label, tilt=60.))
    if flow == 'A3':
        data['position2']['y'] = .40
    position = tuple(data['position2'][k] for k in 'xyz')
    q = tuple(data['orientation'][k] for k in 'xyzw')
    phase = s.state
    guard = s.repeated_pick_guard = RepeatedPickGuard()
    for _ in range(2):
        guard.begin(guard.record(phase, label, (position, q)))
        guard.complete(.02, 10.)
    saved_attachment, faces = s.attached_workpiece, dict(s.workpiece_faces)
    data['position2']['x'] += .005
    data['orientation'] = {k: -v for k, v in data['orientation'].items()}
    for _ in range(2):
        s.queue = json.dumps(data).encode()
        node.tick(s)
        assert s.state == phase and s.grasp_photo_ready and guard.count == 2
        assert not s.targets and not s.post_grasp_targets
        assert s.attached_workpiece == saved_attachment and s.workpiece_faces == faces
        assert sent[-1] == ('mqtt', ('waitingforphoto', 'no'), {'qos': 0, 'retain': False})
        assert reports[-1][0] == 'repeated_pick_ignored'
    data['position2']['x'] += .04
    s.queue = json.dumps(data).encode()
    node.tick(s)
    assert s.state != phase
    assert guard.count == 2  # New plan must complete before counting.


def test_repeat_no_publish_failure_stops(monkeypatch):
    node, s, _, _ = make_scene(monkeypatch, 'left')
    s.grasp_process = 'grasp'
    data = json.loads(payload('left', tilt=60.))
    guard = s.repeated_pick_guard = RepeatedPickGuard()
    record = guard.record(s.state, data['label'],
                          (tuple(data['position2'][k] for k in 'xyz'),
                           tuple(data['orientation'][k] for k in 'xyzw')))
    for _ in range(2):
        guard.begin(record)
        guard.complete(.02, 10.)
    s.mqtt.publish = lambda *args, **kwargs: NS(rc=4)
    s.queue = json.dumps(data).encode()
    node.tick(s)
    assert s.state == 'fault' and not s.grasp_photo_ready


@pytest.mark.parametrize('flow', ['A2', 'A3'])
@pytest.mark.parametrize('second', [False, True])
def test_two_completed_cycles_then_third_is_skipped(monkeypatch, flow, second):
    import time
    from test_a2 import advance
    node, s, sent, reports = make_scene(monkeypatch, 'left', second=second)
    s.grasp_process = 'grasp'
    s.workpiece_range = dict(x_min=.46, x_max=.94, y_min=-.25, y_max=.25)
    s.get_clock = lambda: NS(now=lambda: NS(nanoseconds=10**9, to_msg=lambda: NS(sec=1, nanosec=0)))
    s.elbow_target_publishers = {'left': NS(get_subscription_count=lambda: 1,
                                             publish=lambda msg: sent.append(('line', msg)))}
    data = json.loads(payload('left', '无遮挡背面', tilt=60.))
    if flow == 'A3':
        data['position2']['y'] = .40
    command_id = 0
    for attempt in (1, 2):
        s.queue = json.dumps(data).encode()
        node.tick(s)
        for task in range(50):
            if s.gripper_pending:
                arm, target, step, stamp = s.gripper_pending
                s.gripper_pending = (arm, target, step, stamp - 1.)
                command_id += 1
                node.on_gripper_state(s, arm, NS(
                    stamp=NS(sec=1, nanosec=0), valid=True, enabled=True, error_code=0,
                    command_id=command_id, position_m=target, target_position_m=target,
                    target_active=True, current_limit_reached=False, holding_position=False,
                    torque_cycle_completed=step.endswith('_pick_close'), at_target=True))
            else:
                if s.post_grasp_targets and s.post_grasp_targets[0][0].endswith('_pick_body_translate'):
                    s.body_pose_feedback = (NS(pose=NS(position=NS(x=.15, y=0., z=.6),
                        orientation=NS(x=0., y=.6, z=0., w=.8))), time.monotonic())
                advance(node, s, 100*attempt + task)
            if s.grasp_photo_ready:
                break
        assert s.grasp_photo_ready and s.repeated_pick_guard.count == attempt
    motion_count = len(sent)
    s.queue = json.dumps(data).encode()
    node.tick(s)
    assert sent[motion_count:] == [('mqtt', ('waitingforphoto', 'no'), {'qos': 0, 'retain': False})]
    assert s.grasp_photo_ready and s.repeated_pick_guard.count == 2
