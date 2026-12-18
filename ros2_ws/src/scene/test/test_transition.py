"""Offline alignment and placement, with controller acknowledgements and gripper feedback."""
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
import yaml

from scene.arm_positions import load_arm_positions
from scene.geometry import quaternion_multiply, compose_pose
from scene.transition import Alignment, axial_target, other, residual_deg, inverse
from test_a2 import make_scene
from test_dry_run import FakeCarNavigation

CONFIG = Path(__file__).parents[1] / 'config'


def params(name):
    return yaml.safe_load((CONFIG / name).read_text())['scene_vision_targets']['ros__parameters']


def yaw(angle):
    return (0., 0., math.sin(angle / 2), math.cos(angle / 2))


@pytest.mark.parametrize('angle', [-90., 0., 30., 90., 180., 270.])
@pytest.mark.parametrize('target', [4.072, 177.9345])
def test_j5_preserves_unique_direction_and_bounds(angle, target):
    goal, predicted = axial_target(yaw(-math.radians(angle)), target, 0., 170.)
    assert abs(math.degrees(goal)) <= 170.
    assert residual_deg(predicted, target) <= 10.
    assert predicted == pytest.approx(quaternion_multiply(yaw(-goal), yaw(-math.radians(angle))))
    if angle == 0. and target > 170.:
        assert math.degrees(goal) == pytest.approx(170.)
        assert residual_deg(predicted, target) == pytest.approx(7.9345)


def grip(command_id, position, hold=False):
    return NS(stamp=NS(sec=10, nanosec=0), valid=True, enabled=True, error_code=0, position_m=position,
              command_id=command_id, target_active=True, target_position_m=position,
              current_limit_reached=hold, holding_position=hold, at_target=not hold)


def mock_scene(monkeypatch, source, face):
    cls, node, sent, reports = make_scene(monkeypatch, source)
    import scene.node as scene_module
    monkeypatch.setattr(scene_module.mqtt, "MQTT_ERR_SUCCESS", 0, raising=False)
    values = params('workpiece_transition.yaml')
    node.alignment = Alignment(NS(declare_parameter=lambda key, default: NS(value=values[key])), list)
    node.arm_positions = load_arm_positions(CONFIG / 'arm_positions_1216.json')
    node.place_transition_points = {s: params('place.yaml')[f'place_{s}_transition_point']
                                    for s in ('left', 'right')}
    node.max_arm_pose_age_ns = 500000000
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=10000000000, to_msg=lambda: None))
    node.place_slot = 1
    node.place_actions = []
    node.place_payload = None
    node.place_target = None
    node.place_items_completed = 0
    node.place_after_handover = False
    node.car_navigation = FakeCarNavigation()
    node.body_pose_ptp_publisher = node.body_pose_publisher
    node.workpiece_grasp_records = {}
    node.handover_y_offset_m = .065
    node.left_handover_y_offset_m = .063
    node.left_post_grasp_joints = node.right_post_grasp_joints = (0.,)*7
    node.left_handover_joints = node.right_handover_joints = (0.,)*7
    node.workpiece_faces[source] = face
    node.attached_workpiece = (source, 0.)
    node.workpiece_attachments[source] = (0., ((0., 0., .2), yaw(0.)))
    node.workpiece_grasp_records[source] = {}
    node.joints = dict(node.alignment.transition)
    node.current_body_joints = lambda: (0.,)*6
    node.current_arm_joints = lambda arm: node.joints[arm]
    node.rotations = {'left': yaw(0.), 'right': yaw(0.)}
    node.current_arm_pose = lambda arm: NS(pose=NS(position=NS(x=.3, y=.2, z=.91),
        orientation=NS(**dict(zip('xyzw', node.rotations[arm])))))
    for arm in ('left', 'right'):
        cls.on_gripper_state(node, arm, grip(1, 0.))
    node.state = 'waiting'
    node.post_grasp_targets = [('body_photo_restore', 'body_pose', (), ())]
    node.grasp_photo_ready = False
    return cls, node, sent, reports


def step(cls, n, sent, task, miss=False):
    if n.state == 'waiting':
        if n.place_step:
            kind, arm = n.place_step
            if kind == 'handover_approach':
                n.rotations[arm] = (1., 0., 0., 0.)
            if kind == 'align_owner':
                n.joints[arm] = n.alignment.transition[arm]
                n.rotations[arm] = yaw(0.)
            if kind == 'align_j5':
                goal = sent[-1][1].position
                assert goal[:4] == list(n.joints[arm][:4])
                assert goal[5:] == [0., 0.]
                n.joints[arm] = goal
                n.rotations[arm] = yaw(goal[4])
            if kind == 'arm_preset':
                relative = n.workpiece_attachments[arm][1]
                n.rotations[arm] = quaternion_multiply(n.alignment.installation, inverse(relative[1]))
            if kind in ('approach', 'lower'):
                pose = sent[-1][1].pose
                position, orientation = compose_pose(
                    tuple(getattr(pose.position, a) for a in 'xyz'),
                    tuple(getattr(pose.orientation, a) for a in 'xyzw'), n.workpiece_attachments[arm][1])
                assert orientation == pytest.approx(n.alignment.installation)
                assert position == pytest.approx((.5, .2, .55 if kind == 'approach' else .5))
        cls.on_control_status(n, NS(data=json.dumps(dict(state='completed', task_id=str(task)))))
    elif n.state == 'next':
        n.next_at = 0.
        cls.tick(n)
    elif n.state == 'gripper_waiting':
        arm, target, kind, stamp = n.gripper_pending
        n.gripper_pending = (arm, target, kind, stamp - 1.)
        hold = kind == 'holder_clamp' and not miss
        cls.on_gripper_state(n, arm, grip(n.alignment.states[arm][1].command_id + 1, .021 if hold else target, hold))
    elif n.state == 'parking_wait':
        n.car_navigation.allow_arrival = True
        cls.poll_car_navigation(n)
    elif n.state == 'place_mqtt_wait':
        n.place_payload = json.dumps(dict(position1=dict(x=.5, y=.2, z=.5),
                                          orientation=dict(x=0., y=1., z=0., w=0.)))
        cls.tick(n)
    else:
        pytest.fail(f'Unexpected state {n.state}')


@pytest.mark.parametrize('source', ['right', 'left'])
@pytest.mark.parametrize('first_face', ['front', 'back'])
@pytest.mark.parametrize('second_face', ['front', 'back', None])
def test_first_alignment_then_placement(monkeypatch, source, first_face, second_face):
    cls, n, sent, reports = mock_scene(monkeypatch, source, first_face)
    owner = source if first_face == 'front' else other(source)
    for task in range(60):
        step(cls, n, sent, task)
        if n.state == 'awaiting_second_target':
            break
    assert n.grasp_photo_ready and n.front_grasp_arms == [owner]
    assert n.alignment.ready == {owner}
    free = other(owner)
    if second_face:
        n.workpiece_faces[free] = second_face
        n.workpiece_attachments[free] = (0., ((0., 0., .2), yaw(0.)))
        n.workpiece_grasp_records[free] = {}
        n.attached_workpiece = (free, 0.)
    n.state = 'idle'
    cls.start_place(n)
    assert n.place_side == owner
    for task in range(100, 225):
        step(cls, n, sent, task)
        if n.state == 'idle':
            break
    assert n.state == 'idle' and reports[-1][0] == 'place_completed', reports[-4:]
    assert not n.alignment.ready and not n.workpiece_attachments
    assert n.place_slot == (3 if second_face else 2)
    moves = [data['step'] for event, data in reports if event == 'place_step_sent']
    assert 'orientation' not in moves
    assert moves.count('lower') == n.place_slot - 1
    assert moves.count('align_j5') >= n.place_slot - 1
    assert moves.count('holder_up') == moves.count('holder_down') == n.place_slot - 1


def test_empty_external_clamp_never_releases_owner(monkeypatch):
    cls, n, sent, reports = mock_scene(monkeypatch, 'right', 'front')
    for task in range(30):
        step(cls, n, sent, task, miss=True)
        if n.state == 'fault':
            break
    assert n.state == 'fault'
    assert not any(topic == 'right_gripper' for topic, *_ in sent)
    assert not n.alignment.ready


def test_excessive_place_rotation_rejected(monkeypatch):
    _, n, _, _ = mock_scene(monkeypatch, 'right', 'front')
    n.alignment.ready.add('right')
    with pytest.raises(ValueError, match='correction'):
        n.alignment.place_orientation(n, 'right', yaw(0.))


def test_support_loss_during_rotation_requests_stop(monkeypatch):
    cls, n, sent, reports = mock_scene(monkeypatch, 'right', 'front')
    stops = []
    n.alignment_stop = NS(publish=stops.append)
    for task in range(30):
        step(cls, n, sent, task)
        if n.place_step == ('align_j5', 'right'):
            break
    assert n.place_step == ('align_j5', 'right')
    cls.on_gripper_state(n, 'left', grip(n.alignment.support_id, 0.))
    assert n.state == 'fault' and not n.place_actions and len(stops) == 1
    assert not n.alignment.ready and n.alignment.fixed_pose is not None


def test_old_hold_feedback_cannot_release_owner(monkeypatch):
    cls, n, sent, reports = mock_scene(monkeypatch, 'right', 'front')
    for task in range(30):
        step(cls, n, sent, task)
        if n.place_step == ('holder_clamp', 'left'):
            break
    n.gripper_pending = (*n.gripper_pending[:3], n.gripper_pending[3] - 1.)
    cls.on_gripper_state(n, 'left', grip(n.alignment.command, .021, True))
    assert n.state == 'gripper_waiting' and n.alignment.support_id is None
    assert not any(topic == 'right_gripper' for topic, *_ in sent)


def test_holder_presets_within_tianji_joint_limits():
    # Signed limits in degrees from tianji /gento_driver/raw_state, 2026-12-18.
    limits = [(-173, 173), (-105, 105), (-173, 173), (-145, 45),
              (-173, 173), (-60, 60), (-90, 90)]
    config = params('workpiece_transition.yaml')
    for side in ('left', 'right'):
        joints = config[f'{side}_pre_workpiece_holder']
        assert len(joints) == len(limits)
        for angle, (low, high) in zip(joints, limits):
            assert low <= math.degrees(angle) <= high


def pending_alignment(monkeypatch, owner, kind):
    cls, n, sent, reports = mock_scene(monkeypatch, owner, 'front')
    for task in range(40):
        step(cls, n, sent, task)
        if n.place_step == (kind, owner):
            return cls, n, sent, reports
    pytest.fail(f'Failed to reach {kind}')


@pytest.mark.parametrize('owner', ['left', 'right'])
@pytest.mark.parametrize('kind', ['owner_release', 'owner_regrasp'])
def test_serial_gap_blocks_progress_until_fresh_hold(monkeypatch, owner, kind):
    cls, n, sent, reports = pending_alignment(monkeypatch, owner, kind)
    helper = other(owner)
    stamp, hold = n.alignment.states[helper]
    n.alignment.states[helper] = (stamp - .65, hold)
    count = len(sent)
    cls.tick(n)
    arm, target, _, when = n.gripper_pending
    n.gripper_pending = (arm, target, kind, when - .2)
    done = grip(n.alignment.command + 1, target)
    cls.on_gripper_state(n, owner, done)
    assert n.state == 'gripper_waiting' and n.alignment.waiting_for_support
    assert len(sent) == count
    cls.on_gripper_state(n, helper, hold)
    assert not n.alignment.waiting_for_support
    cls.on_gripper_state(n, owner, done)
    assert n.state == 'next' and n.gripper_pending is None


@pytest.mark.parametrize('failure', ['timeout', 'disabled', 'error', 'lost', 'changed'])
def test_support_fault_during_release(monkeypatch, failure):
    cls, n, sent, reports = pending_alignment(monkeypatch, 'left', 'owner_release')
    stamp, hold = n.alignment.states['right']
    n.alignment.states['right'] = (stamp - .65, hold)
    cls.tick(n)
    assert n.state == 'gripper_waiting'
    if failure == 'timeout':
        n.alignment.states['right'] = (stamp - 1.1, hold)
        cls.tick(n)
    else:
        if failure == 'disabled':
            hold.enabled = False
        if failure == 'error':
            hold.error_code = 4
        if failure == 'lost':
            hold.holding_position = False
        if failure == 'changed':
            hold.command_id += 1
        cls.on_gripper_state(n, 'right', hold)
    assert n.state == 'fault' and not n.place_actions


def test_j5_support_timeout_at_one_second(monkeypatch):
    cls, n, sent, reports = pending_alignment(monkeypatch, 'left', 'align_j5')
    stops = []
    n.alignment_stop = NS(publish=stops.append)
    stamp, hold = n.alignment.states['right']
    import scene.transition as transition
    monkeypatch.setattr(transition, 'time', NS(monotonic=lambda: stamp))
    for age in (.533, .999):
        n.alignment.states['right'] = (stamp - age, hold)
        cls.tick(n)
        assert n.state == 'waiting' and not stops
    n.alignment.states['right'] = (stamp - 1., hold)
    cls.tick(n)
    assert n.state == 'fault' and len(stops) == 1


def test_late_hold_cannot_overwrite_timeout_between_ticks(monkeypatch):
    cls, n, sent, reports = pending_alignment(monkeypatch, 'right', 'owner_release')
    stamp, hold = n.alignment.states['left']
    n.alignment.states['left'] = (stamp - 1.01, hold)
    cls.on_gripper_state(n, 'left', hold)
    assert n.state == 'fault' and not n.place_actions


def test_gripper_stamp_independent_of_arm_pose_timeout(monkeypatch):
    cls, n, _, _ = mock_scene(monkeypatch, 'left', 'front')
    msg = grip(2, .02, True)
    msg.stamp = NS(sec=9, nanosec=467000000)
    cls.on_gripper_state(n, 'right', msg)
    assert n.alignment.feedback('right') is msg
    old = grip(3, .01, True)
    old.stamp = NS(sec=9, nanosec=0)
    cls.on_gripper_state(n, 'right', old)
    assert n.alignment.feedback('right') is msg
    assert n.max_arm_pose_age_ns == 500000000


def test_j5_error_128_stops_immediately(monkeypatch):
    cls, n, _, _ = pending_alignment(monkeypatch, 'left', 'align_j5')
    stops = []
    n.alignment_stop = NS(publish=stops.append)
    fault = grip(n.alignment.support_id, .012)
    fault.error_code = 128
    fault.enabled = False
    cls.on_gripper_state(n, 'right', fault)
    assert n.state == 'fault' and len(stops) == 1
