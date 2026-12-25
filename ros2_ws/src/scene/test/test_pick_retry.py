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


@pytest.mark.parametrize('flow', ['A1', 'A2', 'A3'])
@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('second', [False, True])
def test_failed_pose_replay_skips_motion_after_recovery(monkeypatch, flow, side, second):
    node, s, sent, reports = make_scene(monkeypatch, side, second=second)
    s.grasp_process = 'grasp'
    s.workpiece_range = dict(x_min=.46, x_max=.94, y_min=-.25, y_max=.25)
    data = json.loads(payload(side, '无遮挡正面', tilt=10. if flow == 'A1' else 60.))
    if flow == 'A3':
        data['position2']['y'] = .40 if side == 'left' else -.40
    phase, hold = s.state, s.attached_workpiece
    s.queue = json.dumps(data).encode()
    node.tick(s)
    assert s.grasp_flow == flow
    s.state = 'waiting'
    s.saw_motion = False
    s.a3_motion_pending = flow == 'A3'
    s.a1_ranking_pending = flow == 'A1'
    s.a3_pick_choices = []
    s.outside_grasp_pending = False
    reason = 'arm0 IK failed: -1010'
    if flow == 'A1':
        reason = 'No feasible A1 orientation in 24 evaluated candidates: ' + reason
    node.on_control_status(s, NS(data=json.dumps(dict(state='rejected', task_id='bad', reason=reason))))
    assert len(s.failed_grasp_poses) == 1
    for i in range(len(s.post_grasp_targets)):
        node.send_post_grasp_next(s)
        node.on_control_status(s, NS(data=json.dumps(dict(state='completed', task_id=str(i)))))
    assert s.state == phase and s.grasp_photo_ready
    node.request_grasp_photo(s)
    data['position2']['x'] += .001
    s.queue = json.dumps(data).encode()
    count = len(sent)
    node.tick(s)
    assert sent[count:] == [('mqtt', ('waitingforphoto', 'no'), {'qos': 0, 'retain': False})]
    assert reports[-1][0] == 'failed_grasp_ignored'
    assert s.state == phase and s.grasp_photo_ready and s.attached_workpiece == hold


def test_failure_memory_scope_and_new_grasp(monkeypatch):
    from scene.pick_retry import failed_pose_match
    node, s, _, _ = make_scene(monkeypatch, 'left')
    key = RepeatedPickGuard.record
    s.failed_grasp_poses = [(key('left', '无遮挡背面', pose()), 'A1'),
                            (key('right', '无遮挡正面', pose(.1)), 'A2')]
    assert failed_pose_match(s, key('left', '有遮挡背面', pose(.02, 10., -1)))[0] == 'A1'
    assert failed_pose_match(s, key('right', '无遮挡正面', pose(.1)))[0] == 'A2'
    for arm, label, target in [('right', '无遮挡背面', pose()), ('left', '无遮挡正面', pose()),
                               ('left', '无遮挡背面', pose(.021)), ('left', '无遮挡背面', pose(0.,11.))]:
        assert failed_pose_match(s, key(arm, label, target)) is None
    s.grasp_require_s6_ready = False
    s.send_parallel_grippers = lambda step: None
    s.state = 'waiting'
    node.handle_start(s, NS(data='grasp'))
    assert len(s.failed_grasp_poses) == 2
    s.state = 'idle'
    node.handle_start(s, NS(data='grasp'))
    assert not s.failed_grasp_poses and s.active_grasp_pose is None


@pytest.mark.parametrize('reason,ran', [('arm0 joint4 VelMax failed: SDK=-12', False),
                                       ('arm0 IK failed: -1010', True)])
def test_transient_or_running_failure_not_remembered(monkeypatch, reason, ran):
    node, s, _, _ = make_scene(monkeypatch, 'left')
    s.queue = payload(tilt=10.)
    node.tick(s)
    assert s.active_grasp_pose is not None
    s.state = 'waiting'
    s.saw_motion = ran
    node.on_control_status(s, NS(data=json.dumps(dict(state='rejected', task_id='error', reason=reason))))
    assert not getattr(s, 'failed_grasp_poses', [])


def test_failure_memory_survives_other_target_before_second_handover(monkeypatch):
    node, s, sent, reports = make_scene(monkeypatch, 'left')
    data = json.loads(payload('left', '无遮挡背面', tilt=10.))
    key = RepeatedPickGuard.record('left', data['label'],
        (tuple(data['position2'].values()), tuple(data['orientation'].values())))
    s.failed_grasp_poses = [(key, 'A1')]
    s.state = 'awaiting_second_target'
    s.back_first_arm = 'left'
    s.queue = json.dumps(data).encode()
    node.tick(s)
    assert reports[-1][0] == 'failed_grasp_ignored'
    assert not s.post_grasp_targets and s.state == 'awaiting_second_target'
    assert sent == [('mqtt', ('waitingforphoto', 'no'), {'qos': 0, 'retain': False})]
