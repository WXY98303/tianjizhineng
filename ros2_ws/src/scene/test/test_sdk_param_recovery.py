"""Tests for scene pre-motion rejection recovery (pre -> body_photo -> no)."""
import json
from types import SimpleNamespace
import pytest

from test_a2 import make_scene, payload, advance
from scene.geometry import tool_z_rotations


def run_recovery_to_completion(VisionTargets, scene, max_steps=10):
    for step in range(max_steps):
        if scene.state not in ('next', 'waiting'):
            break
        if not scene.post_grasp_targets and scene.state == 'next':
            break
        advance(VisionTargets, scene, 500 + step)


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('second', [False, True])
@pytest.mark.parametrize('reason', [
    'arm0 joint4 VelMax failed: SDK=-12',
    'Read elbow DH dimensions failed: SDK=-12',
    'arm0 elbow Y constraint failed at point 3: elbow y=0.300',
    'arm1 tool-tip Y constraint failed at point 5: tip y=-0.300',
])
def test_a1_ranked_pre_motion_rejection_recovers_to_pre_photo_and_sends_no(
        monkeypatch, side, second, reason):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, side, second)
    scene.a1_ranking_pending = True
    scene.grasp_flow = 'A1'
    scene.target_index = 0
    scene.saw_motion = False
    scene.grasp_photo_ready = False
    scene.yaw_candidates = list(tool_z_rotations((0., 0., 0., 1.)))
    scene.yaw_index = 0
    scene.state = 'waiting'
    scene.targets = [(side, (.6, .1, .5), (0., 0., 0., 1.), (.6, .1, .7))] * 2
    attachments = dict(scene.workpiece_attachments)

    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'rejected', 'task_id': 'sdk-param-reject', 'reason': reason,
    })))

    assert not scene.a1_ranking_pending
    assert not scene.targets
    assert scene.state == 'next'
    assert not scene.grasp_photo_ready
    assert [step[0] for step in scene.post_grasp_targets] == [
        f'{side}_ik_recovery_pre', 'ik_recovery_body_photo']
    assert reports[-1][0] == 'ik_recovery_started'

    before = len(sent)
    run_recovery_to_completion(VisionTargets, scene)
    assert [item[0] for item in sent[before:]] == [f'{side}_joints', 'body_pose', 'mqtt']
    assert sent[-1] == ('mqtt', ('waitingforphoto', 'no'), {'qos': 0, 'retain': False})
    assert scene.grasp_photo_ready
    assert scene.state == ('awaiting_second_target' if second else 'idle')
    assert scene.workpiece_attachments == attachments
    assert reports[-1][0] == 'ik_recovery_completed'

    # Scene accepts the next vision target after recovery completes.
    scene.queue = None
    next_msg = payload(side)
    VisionTargets.on_message(scene, None, None, SimpleNamespace(
        topic='vs/workpiece/6d_pose', retain=False, payload=next_msg))
    assert scene.queue == next_msg


def test_sdk_minus_12_does_not_waste_yaw_retries_before_recovery(monkeypatch):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.allow_tool_z_rotation = True
    scene.grasp_flow = 'A1'
    scene.saw_motion = False
    scene.yaw_candidates = list(tool_z_rotations((0., 0., 0., 1.)))
    scene.yaw_index = 0
    scene.state = 'waiting'
    scene.targets = [('left', (.6, .1, .5), (0., 0., 0., 1.), (.6, .1, .7))]

    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'rejected', 'task_id': 'sdk12',
        'reason': 'arm0 joint4 VelMax failed: SDK=-12',
    })))

    assert reports[-1][0] == 'ik_recovery_started'
    assert not any(event == 'retrying_orientation' for event, _ in reports)
    assert [step[0] for step in scene.post_grasp_targets] == [
        'left_ik_recovery_pre', 'ik_recovery_body_photo']


@pytest.mark.parametrize('pending_attr', [
    'outside_grasp_pending',
    'body_pre_grasp_pending',
    'body_shift_pending',
    'body_lower_pending',
])
@pytest.mark.parametrize('second', [False, True])
def test_pre_arm_stage_sdk_minus_12_recovers_to_pre_photo_and_sends_no(
        monkeypatch, pending_attr, second):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left', second)
    setattr(scene, pending_attr, True)
    scene.saw_motion = False
    scene.grasp_photo_ready = False
    scene.state = 'waiting'
    scene.targets = [('left', (.6, .1, .5), (0., 0., 0., 1.), (.6, .1, .7))]

    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'rejected', 'task_id': 'pre-stage-sdk12',
        'reason': 'Body joint2 VelMax failed: SDK=-12',
    })))

    assert not getattr(scene, pending_attr)
    assert not scene.targets
    assert scene.state == 'next'
    assert [step[0] for step in scene.post_grasp_targets] == [
        'left_ik_recovery_pre', 'ik_recovery_body_photo']
    run_recovery_to_completion(VisionTargets, scene)
    assert sent[-1] == ('mqtt', ('waitingforphoto', 'no'), {'qos': 0, 'retain': False})
    assert scene.grasp_photo_ready
    assert scene.state == ('awaiting_second_target' if second else 'idle')


@pytest.mark.parametrize('stage', ['translate', 'descend'])
def test_a3_sdk_minus_12_skips_radial_retries_and_recovers(monkeypatch, stage):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'right')
    scene.a3_motion_pending = True
    scene.a3_stage = stage
    scene.a2_wait_state = 'idle'
    scene.pick_opening = .040
    scene.a3_pick_choices = [(0., (0., 0., 0., 1.)), (5., (0., 0., 0., 1.))]
    scene.saw_motion = False
    scene.state = 'waiting'
    scene.targets = [('right', (.6, -.3, .5), (0., 0., 0., 1.), (.6, -.3, .3))]

    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'rejected', 'task_id': 'a3-sdk12',
        'reason': 'arm1 joint4 VelMax failed: SDK=-12',
    })))

    assert not scene.a3_motion_pending
    assert scene.a3_stage == 'ik_recovery'
    assert reports[-1][0] == 'ik_recovery_started'
    assert [step[0] for step in scene.post_grasp_targets] == [
        'right_ik_recovery_pre', 'ik_recovery_body_photo']


@pytest.mark.parametrize('status_payload,saw_motion,restore_mode,expected_state', [
    ({'state': 'rejected', 'reason': 'arm0 joint4 VelMax failed: SDK=-12'}, True, False, 'idle'),
    ({'state': 'fault', 'reason': 'arm0 joint4 VelMax failed: SDK=-12'}, False, False, 'idle'),
    ({'state': 'stopped', 'reason': 'arm0 joint4 VelMax failed: SDK=-12'}, False, False, 'idle'),
    ({'state': 'rejected', 'reason': 'arm0 joint4 VelMax failed: SDK=-12', 'reconnect_required': True}, False, False, 'reconnect_waiting'),
    ({'state': 'rejected', 'reason': 'arm0 joint4 VelMax failed: SDK=-12'}, False, True, 'idle'),
    ({'state': 'rejected', 'reason': 'Driver fault is latched; reset required'}, False, False, 'idle'),
])
def test_unsafe_or_post_motion_rejections_do_not_recover_or_send_no(
        monkeypatch, status_payload, saw_motion, restore_mode, expected_state):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.grasp_flow = 'A1'
    scene.saw_motion = saw_motion
    scene.restore_mode = restore_mode
    scene.grasp_photo_ready = False
    scene.state = 'waiting'
    scene.targets = [('left', (.6, .1, .5), (0., 0., 0., 1.), (.6, .1, .7))]
    scene.yaw_candidates = list(tool_z_rotations((0., 0., 0., 1.)))
    scene.yaw_index = 0

    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'task_id': 'unsafe-case', **status_payload,
    })))

    assert scene.state == expected_state
    assert not scene.post_grasp_targets
    assert not scene.grasp_photo_ready
    assert not sent
    assert reports[-1][0] == 'rejected'


def test_recovery_step_rejection_never_loops(monkeypatch):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.state = 'waiting'
    scene.saw_motion = False
    scene.grasp_photo_ready = False
    scene.post_grasp_targets = [
        ('left_ik_recovery_pre', 'joints', scene.arm_positions['pre', 'left'], None),
        VisionTargets.photo_target(scene, 'ik_recovery_body_photo'),
    ]

    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'rejected', 'task_id': 'recovery-failed',
        'reason': 'arm0 joint4 VelMax failed: SDK=-12',
    })))

    assert scene.state == 'idle'
    assert not scene.post_grasp_targets
    assert not scene.grasp_photo_ready
    assert not sent
    assert reports[-1][0] == 'rejected'
