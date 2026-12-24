"""Offline alignment and placement, with controller acknowledgements and gripper feedback."""
import json
import math
import time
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


RIGHT_ZERO = (.04649147, .69070628, .70557675, .15140949)
LEFT_ZERO = (.04649147, -.69070628, .70557675, -.15140949)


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


def grip(command_id, position, hold=False, torque=False):
    return NS(stamp=NS(sec=10, nanosec=0), valid=True, enabled=True, error_code=0, position_m=position,
              command_id=command_id, target_active=True, target_position_m=position,
              current_limit_reached=hold, holding_position=hold, torque_holding=torque, at_target=not (hold or torque))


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
    node.body_pose_feedback = (NS(pose=NS(position=NS(x=-.05, y=.02, z=.5),
                                         orientation=NS(x=0., y=.6, z=0., w=.8))), time.monotonic())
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
                n.rotations[arm] = LEFT_ZERO if arm == 'left' else RIGHT_ZERO
                cls.on_gripper_state(n, arm, grip(5, .026061, True))
            if kind in ('align_j5', 'turn_left_j5', 'turn_right_j5'):
                goal = sent[-1][1].position
                assert goal[:4] == list(n.joints[arm][:4])
                assert goal[5:] == [0., 0.]
                n.joints[arm] = goal
                n.rotations[arm] = quaternion_multiply(LEFT_ZERO if arm == 'left' else RIGHT_ZERO, yaw(goal[4]))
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
        assert sent[-1][1].action == (6 if kind == 'holder_clamp' else
                                        7 if kind == 'owner_regrasp' or 'handover_grasp' in kind else 0)
        hold = (kind == 'holder_clamp' and not miss) or kind == 'owner_regrasp' or 'handover_grasp' in kind
        cls.on_gripper_state(n, arm, grip(n.alignment.states[arm][1].command_id + 1, .021 if hold else target,
                                         hold and kind != 'holder_clamp', hold and kind == 'holder_clamp'))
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
    done = grip(n.alignment.command + 1, target, kind == 'owner_regrasp')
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
            hold.torque_holding = False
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


def test_left_turn_first_round_with_clockwise_offset(monkeypatch):
    cls, n, sent, reports = mock_scene(monkeypatch, 'left', 'front')
    q = (2.0695764943658808e-05, -4.1977127554736204e-06, .9238821827384623, -.382677033505382)
    n.workpiece_attachments['left'] = (135., ((.0000155824, .00000196, .199999803), q))
    for task in range(45):
        step(cls, n, sent, task)
        if n.state == 'awaiting_second_target':
            break
    assert n.state == 'awaiting_second_target'
    plan, = [d for event, d in reports if event == 'left_workpiece_turn_planned']
    assert math.degrees(plan['target_rad']) == pytest.approx(170.)
    assert plan['residual_deg'] == pytest.approx(5., abs=.02)


def test_left_turn_recorded_grasp_and_regrasp(monkeypatch):
    cls, n, sent, reports = mock_scene(monkeypatch, 'left', 'front')
    q = (6.9652403725875556e-06, -1.3443559023478685e-06, .4999982868024456, .8660263928681953)
    n.workpiece_attachments['left'] = (-60., ((.000001523, -.000003123, .199997738), q))
    for task in range(45):
        step(cls, n, sent, task)
        if n.state == 'awaiting_second_target':
            break
    assert n.state == 'awaiting_second_target'
    plan, = [d for event, d in reports if event == 'left_workpiece_turn_planned']
    assert math.degrees(plan['target_rad']) == pytest.approx(-20., abs=.02)
    checks = [d for event, d in reports if event == 'left_alignment_check']
    assert len(checks) >= 2
    for check in checks:
        assert check['error_deg'] < .01
        assert abs(sum(a*b for a,b in zip(check['workpiece_xyzw'],
                    (.19254548, .66494535, -.61125554, .38358908)))) == pytest.approx(1., abs=1e-5)
    moves = [d['step'] for event, d in reports if event == 'place_step_sent']
    assert moves.index('turn_left_j5') < moves.index('align_helper') < moves.index('align_j5')


def test_left_turn_full_orientation_tolerance(monkeypatch):
    _, n, _, _ = mock_scene(monkeypatch, 'left', 'front')
    n.alignment.owner = 'left'
    def tilted(angle):
        half = math.radians(angle)/2
        return quaternion_multiply(n.alignment.targets['left'], (math.sin(half), 0., 0., math.cos(half)))
    n.alignment.check_orientation(n, tuple(-v for v in tilted(10.)))
    with pytest.raises(ValueError, match='orientation error'):
        n.alignment.check_orientation(n, tilted(10.001))


def test_left_unreachable_tilt_rejected_before_helper(monkeypatch):
    cls, n, sent, reports = mock_scene(monkeypatch, 'left', 'front')
    n.workpiece_attachments['left'] = (0., ((0., 0., .2), (1., 0., 0., 0.)))
    for task in range(12):
        step(cls, n, sent, task)
        if n.state == 'fault':
            break
    assert n.state == 'fault'
    assert not any(d['step'] in ('turn_left_j5', 'align_helper')
                   for event, d in reports if event == 'place_step_sent')


def test_left_turn_lost_grip_stops(monkeypatch):
    side = 'left'
    cls, n, sent, reports = pending_alignment(monkeypatch, side, f'turn_{side}_j5')
    stops = []
    n.alignment_stop = NS(publish=stops.append)
    cls.on_gripper_state(n, side, grip(5, 0.))
    assert n.state == 'fault' and len(stops) == 1 and not n.place_actions


def test_left_already_at_target_skips_turn(monkeypatch):
    cls, n, sent, reports = mock_scene(monkeypatch, 'left', 'front')
    relative = quaternion_multiply(inverse(LEFT_ZERO), n.alignment.targets['left'])
    n.workpiece_attachments['left'] = (-150., ((0., 0., .2), relative))
    for task in range(15):
        step(cls, n, sent, task)
        if n.place_step == ('align_helper', 'right'):
            break
    assert n.place_step == ('align_helper', 'right')
    assert not any(event == 'left_workpiece_turn_planned' for event, _ in reports)


def test_left_turn_wrong_flange_blocks_helper(monkeypatch):
    cls, n, sent, reports = pending_alignment(monkeypatch, 'left', 'turn_left_j5')
    for task in range(40, 46):
        step(cls, n, sent, task)
        if n.state == 'next' and n.place_actions[0][0] == 'align_helper':
            break
    n.rotations['left'] = LEFT_ZERO
    step(cls, n, sent, 47)
    assert n.state == 'fault' and not n.place_actions
    assert not any(d['step'] == 'align_helper' for event, d in reports if event == 'place_step_sent')


@pytest.mark.parametrize('terminal', ['completed', 'fault'])
def test_first_trip_after_extra_alignment_requires_carry(monkeypatch, terminal):
    cls, n, sent, reports = mock_scene(monkeypatch, 'left', 'front')
    n.alignment.ready.add('left')
    n.place_after_handover = True
    n.place_active = True
    cls.plan_next_place(n)
    assert n.place_step == ('dual_carry', 'grasp_success_cat_move_Arms_posture')
    assert list(sent[-1][1].position) == [
        *n.arm_positions[n.arm_positions[16], 'left'], *n.arm_positions[n.arm_positions[16], 'right']]
    n.car_navigation.on_start.assert_not_called()
    cls.on_control_status(n, NS(data=json.dumps(dict(state=terminal, task_id='carry'))))
    n.car_navigation.on_start.assert_not_called()
    if terminal == 'completed':
        step(cls, n, sent, 1)
        n.car_navigation.on_start.assert_called_once()
    else:
        assert n.state == 'fault'


@pytest.mark.parametrize('owner', ['left', 'right'])
def test_alignment_gripper_widths(monkeypatch, owner):
    cls, n, sent, reports = mock_scene(monkeypatch, owner, 'front')
    commands = []
    for task in range(45):
        step(cls, n, sent, task)
        if n.state == 'gripper_waiting':
            commands.append(n.gripper_pending[:3])
        if n.state == 'awaiting_second_target':
            break
    helper = other(owner)
    assert commands == [
        (helper, .040, 'holder_open'), (helper, 0., 'holder_clamp'),
        (owner, 0., 'owner_release'), (owner, .027, 'owner_regrasp'),
        (helper, .040, 'holder_release'), (helper, 0., 'holder_reset')]


def test_clamp_target_must_be_below_opening():
    values = params('workpiece_transition.yaml')
    values['holder_clamp_m'] = values['holder_open_m']
    with pytest.raises(ValueError, match='holder_clamp_m'):
        Alignment(NS(declare_parameter=lambda key, default: NS(value=values[key])), list)


def test_right_stays_at_transition_until_left_clamp(monkeypatch):
    cls, n, sent, reports = mock_scene(monkeypatch, 'right', 'front')
    n.grasp_photo_preset = 'body_photo1'
    q = (-5.90272298e-7, -4.79601102e-6, -.9914446203, .13052802315)
    n.workpiece_attachments['right'] = (165., ((-.000001653, .000003606, .199998716), q))
    for task in range(45):
        step(cls, n, sent, task)
        if n.state == 'awaiting_second_target':
            break
    assert n.state == 'awaiting_second_target'
    assert not any(event in ('right_workpiece_turn_planned', 'right_alignment_check')
                   for event, _ in reports)
    steps = [(d['step'], d['arm']) for event, d in reports
             if event in ('place_step_sent', 'gripper_sent')]
    assert ('turn_right_j5', 'right') not in steps
    assert steps[steps.index(('align_owner', 'right')) + 1] == ('align_helper', 'left')
    order = [('align_owner', 'right'), ('align_helper', 'left'), ('holder_clamp', 'left'),
             ('owner_release', 'right'), ('align_j5', 'right'), ('owner_regrasp', 'right')]
    assert list(map(steps.index, order)) == sorted(map(steps.index, order))


def test_right_lost_grip_blocks_left_approach(monkeypatch):
    cls, n, sent, reports = pending_alignment(monkeypatch, 'right', 'align_owner')
    step(cls, n, sent, 39)
    cls.on_gripper_state(n, 'right', grip(5, 0.))
    for task in range(40, 44):
        if n.state == 'fault':
            break
        step(cls, n, sent, task)
    assert n.state == 'fault' and not n.place_actions
    assert not any(d['step'] == 'align_helper' for event, d in reports if event == 'place_step_sent')


@pytest.mark.parametrize('first', [True, False])
@pytest.mark.parametrize('result', ['completed', 'rejected', 'stale', 'missing'])
@pytest.mark.parametrize('distance', [None, .075])
def test_grasp_home_waits_for_vertical_lift(monkeypatch, first, result, distance):
    cls, n, sent, _ = mock_scene(monkeypatch, 'left', 'front')
    if distance is not None:
        n.grasp_home_lift_m = distance
    if first:
        step(cls, n, sent, 1)  # photo restoration completed
    else:
        n.post_grasp_targets = cls.final_cleanup_targets(n)
        n.state = 'next'
    sent.clear()
    if result == 'stale':
        n.body_pose_feedback = (n.body_pose_feedback[0], time.monotonic() - 1.)
    elif result == 'missing':
        n.body_pose_feedback = None
    step(cls, n, sent, 2)
    if result in ('missing', 'stale'):
        assert n.state == 'fault' and not sent
        return
    assert n.state == 'waiting' and [name for name, _ in sent] == ['body_pose']
    command = sent[0][1]
    assert command.header.frame_id == 'body_base'
    assert tuple(getattr(command.pose.position, k) for k in 'xyz') == pytest.approx((-.05, .02, .5 + (distance or .10)))
    assert tuple(getattr(command.pose.orientation, k) for k in 'xyzw') == (0., .6, 0., .8)
    cls.on_control_status(n, NS(data=json.dumps(dict(state=result, task_id='lift'))))
    if result == 'rejected':
        assert not n.place_actions and not n.post_grasp_targets and len(sent) == 1
        return
    assert n.state == 'next'
    step(cls, n, sent, 3)
    assert [name for name, _ in sent] == ['body_pose', 'body_joints']
    assert list(sent[-1][1].position) == [0.] * 6


@pytest.mark.parametrize('owner', ['left', 'right'])
@pytest.mark.parametrize('opening', [.001641, .039])
def test_external_torque_hold_ignores_opening(monkeypatch, owner, opening):
    cls, n, sent, _ = mock_scene(monkeypatch, owner, 'front')
    helper = other(owner)
    for task in range(40):
        step(cls, n, sent, task)
        if n.place_step == ('holder_clamp', helper):
            break
    assert n.place_step == ('holder_clamp', helper)
    arm, target, kind, stamp = n.gripper_pending
    n.gripper_pending = (arm, target, kind, stamp - 1.)
    hold = grip(n.alignment.command + 1, opening, torque=True)
    hold.target_position_m = .002585
    cls.on_gripper_state(n, helper, hold)
    assert n.alignment.support_id == hold.command_id
    step(cls, n, sent, 41)
    assert n.place_step == ('owner_release', owner)
    hold.position_m = .0001
    cls.on_gripper_state(n, helper, hold)
    assert n.alignment.check_support(n)
    hold.torque_holding = False
    cls.on_gripper_state(n, helper, hold)
    assert n.state == 'fault'


def photo2_right_scene(monkeypatch):
    cls, n, sent, reports = mock_scene(monkeypatch, 'right', 'front')
    n.grasp_photo_preset = 'body_photo2'
    # Recorded right-hand attachment after the back-face handover.
    relative = ((.005040386, .000363594, .2), (.000138261, .000956555, .991430972, -.130628072))
    n.workpiece_attachments['right'] = (165., relative)
    return cls, n, sent, reports


def test_photo2_right_turn_before_left_clamp(monkeypatch):
    cls, n, sent, reports = photo2_right_scene(monkeypatch)
    for task in range(50):
        step(cls, n, sent, task)
        if n.state == 'awaiting_second_target':
            break
    assert n.state == 'awaiting_second_target'
    plan, = [d for event, d in reports if event == 'right_workpiece_turn_planned']
    assert math.degrees(plan['target_rad']) == pytest.approx(90., abs=.1)
    assert plan['target_xyzw'] == pytest.approx((-.383241, .575682, .468164, .550036), abs=1e-6)
    checks = [d for event, d in reports if event == 'right_alignment_check']
    assert len(checks) == 2 and all(d['error_deg'] <= 10 for d in checks)
    steps = [d['step'] for event, d in reports if event in ('place_step_sent', 'gripper_sent')]
    order = ['align_owner', 'turn_right_j5', 'align_helper', 'holder_clamp', 'owner_release', 'align_j5']
    assert list(map(steps.index, order)) == sorted(map(steps.index, order))


@pytest.mark.parametrize('before_release', [False, True])
def test_photo2_right_drift_blocks_next_motion(monkeypatch, before_release):
    cls, n, sent, reports = photo2_right_scene(monkeypatch)
    blocked = 'owner_release' if before_release else 'align_helper'
    for task in range(40):
        step(cls, n, sent, task)
        if n.state == 'next' and n.place_actions[0][0] == blocked:
            n.rotations['right'] = quaternion_multiply(n.rotations['right'], yaw(math.radians(11)))
            step(cls, n, sent, task + 1)
            break
    assert n.state == 'fault'
    assert not any(d['step'] == blocked for e, d in reports if e in ('place_step_sent', 'gripper_sent'))


@pytest.mark.parametrize('opening', [0., .026061, .050])
def test_regrasp_only_accepts_current_hold(monkeypatch, opening):
    cls, n, sent, _ = pending_alignment(monkeypatch, 'left', 'owner_regrasp')
    arm, target, kind, when = n.gripper_pending
    n.gripper_pending = (arm, target, kind, when - .2)
    feedback = grip(n.alignment.command + 1, opening, True)
    feedback.target_position_m = target
    cls.on_gripper_state(n, arm, feedback)
    assert n.state == 'next'
    step(cls, n, sent, 42)
    assert n.place_step == ('holder_release', 'right')


def test_position_only_regrasp_allows_external_release(monkeypatch):
    cls, n, sent, _ = pending_alignment(monkeypatch, 'left', 'owner_regrasp')
    arm, target, kind, when = n.gripper_pending
    n.gripper_pending = (arm, target, kind, when - .2)
    count = len(sent)
    cls.on_gripper_state(n, arm, grip(n.alignment.command + 1, target))
    assert n.state == 'next'
    step(cls, n, sent, 42)
    assert n.place_step == ('holder_release', 'right')


def interrupted_j5(monkeypatch):
    cls, n, sent, _ = pending_alignment(monkeypatch, 'left', 'align_j5')
    n.alignment_pause = NS(get_subscription_count=lambda: 1, publish=lambda m: sent.append(('pause', m.data)))
    n.alignment_stop = NS(publish=lambda m: sent.append(('stop', m)))
    cls.on_control_status(n, NS(data=json.dumps(dict(state='running', task_id='j5'))))
    fault = grip(n.alignment.support_id, .02225)
    fault.error_code = 128
    fault.enabled = fault.target_active = False
    cls.on_gripper_state(n, 'right', fault)
    assert n.state == 'alignment_recovery' and sent[-1] == ('pause', 'j5')
    return cls, n, sent, fault


def clear_right(cls, n):
    cleared = grip(n.alignment.support_id, .02225)
    cleared.homed = True
    cleared.at_target = cleared.target_active = False
    cls.on_gripper_state(n, 'right', cleared)
    cls.on_gripper_state(n, 'left', grip(n.alignment.release_id, 0.))


def confirm_pause(cls, n):
    cls.on_control_status(n, NS(data=json.dumps(dict(state='paused', task_id='j5', terminal=True))))


@pytest.mark.parametrize('clear_first', [True, False])
def test_right_128_reclamps_then_resumes_j5(monkeypatch, clear_first):
    cls, n, sent, fault = interrupted_j5(monkeypatch)
    a = n.alignment
    original = a.goal
    n.joints['left'] = (*n.joints['left'][:4], (a.previous + a.segment_start)/2, 0., 0.)
    cls.on_gripper_state(n, 'right', fault)
    first, second = (clear_right, confirm_pause) if clear_first else (confirm_pause, clear_right)
    first(cls, n)
    cls.tick(n)
    assert sent[-1] == ('pause', 'j5')
    second(cls, n)
    cls.tick(n)
    assert sent[-1][0] == 'right_gripper' and sent[-1][1].position_m == a.clamp
    assert sent[-1][1].action == 6
    cls.tick(n)
    assert sent[-1][0] == 'right_gripper'
    held = grip(a.support_id + 1, .01891, torque=True)
    held.homed = True
    cls.on_gripper_state(n, 'right', held)
    cls.tick(n)
    assert a.support_id == held.command_id and a.recovery is None
    assert n.state == 'waiting' and n.place_step == ('align_j5', 'left')
    assert sent[-1][0] == 'left_joints' and abs(sent[-1][1].position[4] - n.joints['left'][4]) <= math.pi/2
    for task in range(42, 64):
        step(cls, n, sent, task)
        if n.state == 'awaiting_second_target':
            break
    assert n.state == 'awaiting_second_target'
    assert n.joints['left'][4] == pytest.approx(original)


@pytest.mark.parametrize('problem', ['no_pause', 'stop', 'clear_timeout', 'other_task', 'motion',
                                     'no_hold', 'new_fault', 'wrong_id', 'unhomed'])
def test_j5_recovery_failure_never_resumes(monkeypatch, problem):
    cls, n, sent, fault = interrupted_j5(monkeypatch)
    count = len(sent)
    a = n.alignment
    if problem == 'no_pause':
        a.recovery.started -= 3.
        cls.tick(n)
        assert sent[-1][0] == 'stop'
    elif problem == 'other_task':
        cls.on_control_status(n, NS(data=json.dumps(dict(state='paused', task_id='x', terminal=True))))
    else:
        confirm_pause(cls, n)
        if problem == 'stop':
            cls.on_alignment_driver_status(n, NS(data='{"state":"stopped"}'))
        elif problem == 'clear_timeout':
            a.recovery.started -= 7.
            cls.tick(n)
        elif problem == 'motion':
            n.current_body_joints = lambda: (.1,) * 6
            clear_right(cls, n)
            cls.tick(n)
        else:
            clear_right(cls, n)
            cls.tick(n)
            response = grip(a.support_id + (2 if problem == 'wrong_id' else 1), 0., problem != 'no_hold')
            response.homed = problem != 'unhomed'
            cls.on_gripper_state(n, 'right', fault if problem == 'new_fault' else response)
            cls.tick(n)
    assert n.state == 'fault' and not n.place_actions
    assert not any(kind.endswith('joints') for kind, _ in sent[count:])


def test_repeated_right_fault_after_resume_recovers_each_new_command(monkeypatch):
    cls, n, sent, fault = interrupted_j5(monkeypatch)
    a = n.alignment
    goal = a.goal
    task = 'j5'
    for count in range(1, 5):
        assert n.state == 'alignment_recovery' and sent[-1] == ('pause', task)
        assert a.recovery_count == count
        cls.on_gripper_state(n, 'right', fault)
        assert sum(kind == 'pause' for kind, _ in sent) == count
        cls.on_control_status(n, NS(data=json.dumps(dict(state='paused', task_id=task, terminal=True))))
        clear_right(cls, n)
        cls.tick(n)
        assert sent[-1][0] == 'right_gripper'
        held = grip(a.support_id + 1, .0189, torque=True)
        held.homed = True
        cls.on_gripper_state(n, 'right', held)
        cls.tick(n)
        assert n.state == 'waiting' and a.support_id == held.command_id and a.goal == goal
        assert sent[-1][0] == 'left_joints'
        task = f'resumed-{count}'
        cls.on_control_status(n, NS(data=json.dumps(dict(state='running', task_id=task))))
        if count < 4:
            fault.command_id = held.command_id
            cls.on_gripper_state(n, 'right', fault)
    step(cls, n, sent, task)
    for task_id in range(50, 80):
        step(cls, n, sent, task_id)
        if n.state == 'awaiting_second_target':
            break
    assert n.state == 'awaiting_second_target'


@pytest.mark.parametrize('case', ['resume', 'end', 'slip', 'no_hold', 'stop', 'moved', 'repeat'])
def test_right_owner_turn_recovery(monkeypatch, case):
    cls, n, sent, reports = photo2_right_scene(monkeypatch)
    n.right_turn_pause = NS(get_subscription_count=lambda: 1, publish=lambda m: sent.append(('pause', m.data)))
    n.alignment_stop = NS(publish=lambda m: sent.append(('stop', m)))
    for task in range(40):
        step(cls, n, sent, task)
        if n.place_step == ('turn_right_j5', 'right'):
            break
    assert n.place_step == ('turn_right_j5', 'right')
    a = n.alignment
    goal = a.owner_j5
    original = n.workpiece_attachments['right']
    cls.on_control_status(n, NS(data=json.dumps(dict(state='running', task_id='j5'))))
    fault = grip(a.turn_grip_id, .02032)
    fault.error_code = 128
    fault.enabled = fault.target_active = False
    cls.on_gripper_state(n, 'right', fault)
    assert n.state == 'alignment_recovery' and sent[-1] == ('pause', 'j5')
    if case == 'stop':
        cls.on_control_status(n, NS(data=json.dumps(dict(state='stopped', task_id='j5'))))
        assert n.state == 'fault'
        return
    confirm_pause(cls, n)
    n.joints['right'] = (*n.joints['right'][:4], goal if case == 'end' else goal/2, 0., 0.)
    n.rotations['right'] = quaternion_multiply(RIGHT_ZERO, yaw(n.joints['right'][4]))
    if case == 'moved':
        n.joints['left'] = (1.,)*7
    cleared = grip(a.turn_grip_id, .0202)
    cleared.homed = True
    cleared.at_target = cleared.target_active = False
    cls.on_gripper_state(n, 'right', cleared)
    cls.on_gripper_state(n, 'left', grip(a.recovery.left_id, 0.))
    cls.tick(n)
    if case == 'moved':
        assert n.state == 'fault' and sent[-1][0] == 'pause'
        return
    assert sent[-1][0] == 'right_gripper' and sent[-1][1].position_m == a.regrasp
    held = grip(a.turn_grip_id + 1, .020 if case == 'slip' else .026, case != 'no_hold')
    held.homed = True
    cls.on_gripper_state(n, 'right', held)
    if case in ('slip', 'no_hold'):
        assert n.state == 'fault'
        return
    cls.tick(n)
    assert n.workpiece_attachments['right'] == original and a.turn_grip_id == held.command_id
    if case == 'end':
        assert n.place_step == ('align_helper', 'left')
        return
    assert n.place_step == a.turn_step and sent[-1][1].position[4] == goal
    if case == 'repeat':
        cls.on_control_status(n, NS(data=json.dumps(dict(state='running', task_id='j5b'))))
        fault.command_id = held.command_id
        cls.on_gripper_state(n, 'right', fault)
        assert n.state == 'alignment_recovery' and sent[-1] == ('pause', 'j5b')
        assert a.recovery_count == 2
        cls.on_control_status(n, NS(data=json.dumps(dict(state='paused', task_id='j5b', terminal=True))))
        cleared.command_id = held.command_id
        cls.on_gripper_state(n, 'right', cleared)
        cls.on_gripper_state(n, 'left', grip(a.recovery.left_id, 0.))
        cls.tick(n)
        assert sent[-1][0] == 'right_gripper'
        second = grip(held.command_id + 1, .026, True)
        second.homed = True
        cls.on_gripper_state(n, 'right', second)
        cls.tick(n)
        assert n.place_step == a.turn_step and sent[-1][1].position[4] == goal
        assert a.turn_grip_id == second.command_id
    step(cls, n, sent, 42)
    step(cls, n, sent, 43)
    assert n.place_step == ('align_helper', 'left')


@pytest.mark.parametrize('source', ['left', 'right'])
@pytest.mark.parametrize('first', [True, False])
@pytest.mark.parametrize('pose', [(0., 0., 0., -1.57, 0., 0., 0.),
                                  (.1, -.1, .1, -1.4, 0., 0., 0.)])
def test_back_handover_empty_arm_returns_configured_pose_before_alignment(monkeypatch, source, first, pose):
    cls, n, sent, _ = mock_scene(monkeypatch, source, 'back')
    receiver = other(source)
    n.post_grasp_targets.clear()
    n.alignment.begin(n, source, first)
    n.alignment.handover_return[source] = pose
    for task in range(30):
        step(cls, n, sent, task)
        if n.place_step == ('handover_retreat', receiver):
            break
    assert n.place_step == ('handover_retreat', receiver)
    for task, kind, side, target in [
        (31, 'handover_return', source, pose),
        (33, 'align_owner', receiver, n.alignment.transition[receiver]),
    ]:
        count = len(sent)
        step(cls, n, sent, task)
        assert n.state == 'next' and len(sent) == count
        step(cls, n, sent, task + 1)
        assert n.place_step == (kind, side) and n.state == 'waiting'
        assert len(sent) == count + 1 and sent[-1][0] == side + '_joints'
        assert sent[-1][1].position == list(target)
    assert n.place_actions[-1] == ('dual_pre', 'pre')


@pytest.mark.parametrize('first', [True, False])
def test_zero_home_lift_goes_directly_to_body_home(monkeypatch, first):
    cls, n, sent, _ = mock_scene(monkeypatch, 'left', 'back')
    n.grasp_home_lift_m = 0.
    n.body_pose_feedback = None
    if first:
        step(cls, n, sent, 1)
    else:
        n.post_grasp_targets = cls.final_cleanup_targets(n)
        n.state = 'next'
    sent.clear()
    step(cls, n, sent, 2)
    assert [name for name, _ in sent] == ['body_joints']
    assert list(sent[0][1].position) == [0.] * 6


def regrasp_fault(cls, n, code=128):
    fault = grip(n.alignment.support_id, .021806)
    fault.enabled = fault.target_active = False
    fault.error_code = code
    cls.on_gripper_state(n, 'right', fault)


def recover_support(cls, n):
    a = n.alignment
    cleared = grip(a.support_id, .021806)
    cleared.homed = True
    cleared.at_target = cleared.target_active = False
    cls.on_gripper_state(n, 'right', cleared)
    cls.tick(n)
    assert n.state == 'alignment_recovery' and a.recovery.sent is None
    left = grip(a.command + 1, .021, True)
    cls.on_gripper_state(n, 'left', left)
    cls.tick(n)
    return left


@pytest.mark.parametrize('problem', ['none', 'stop', 'wrong_width', 'other_error', 'timeout',
                                      'lost_left', 'wrong_id', 'body_motion', 'new_fault'])
def test_right_support_recovery_during_owner_regrasp(monkeypatch, problem):
    cls, n, sent, reports = pending_alignment(monkeypatch, 'left', 'owner_regrasp')
    a = n.alignment
    count = len(sent)
    pending = n.gripper_pending
    regrasp_fault(cls, n, 4 if problem == 'other_error' else 128)
    if problem == 'other_error':
        assert n.state == 'fault' and len(sent) == count
        return
    assert n.state == 'alignment_recovery' and len(sent) == count
    if problem == 'stop':
        cls.on_control_status(n, NS(data=json.dumps(dict(state='stopped'))))
    elif problem == 'timeout':
        a.recovery.started -= 7
        cls.tick(n)
    elif problem == 'wrong_id':
        cls.on_gripper_state(n, 'left', grip(a.command + 2, .021, True))
    else:
        if problem == 'body_motion':
            n.current_body_joints = lambda: (.1,)*6
        left = recover_support(cls, n)
        if problem != 'body_motion':
            assert len(sent) == count + 1 and sent[-1][0] == 'right_gripper'
            assert sent[-1][1].position_m == a.clamp
            if problem == 'lost_left':
                cls.on_gripper_state(n, 'left', grip(left.command_id, 0.))
            elif problem == 'new_fault':
                regrasp_fault(cls, n)
            else:
                held = grip(a.support_id + 1, .030 if problem == 'wrong_width' else .021, torque=True)
                held.homed = True
                cls.on_gripper_state(n, 'right', held)
                cls.tick(n)
    if problem not in ('none', 'wrong_width'):
        assert n.state == 'fault' and not n.place_actions
        return
    assert n.state == 'gripper_waiting' and n.gripper_pending == pending
    assert a.support_id == held.command_id and a.recovery is None
    n.gripper_pending = (*pending[:3], pending[3] - .2)
    cls.on_gripper_state(n, 'left', left)
    assert n.state == 'next' and a.fixed_pose is None
    step(cls, n, sent, 80)
    assert n.place_step == ('holder_release', 'right')
    assert [name for name, _ in sent[count:]] == ['right_gripper', 'right_gripper']


def test_right_fault_during_j5_then_again_during_left_regrasp(monkeypatch):
    cls, n, sent, _ = interrupted_j5(monkeypatch)
    a = n.alignment
    confirm_pause(cls, n)
    clear_right(cls, n)
    cls.tick(n)
    hold = grip(a.support_id + 1, .0184913, torque=True)
    hold.homed = True
    cls.on_gripper_state(n, 'right', hold)
    cls.tick(n)
    for task in range(50, 70):
        step(cls, n, sent, task)
        if n.place_step == ('owner_regrasp', 'left'):
            break
    assert n.place_step == ('owner_regrasp', 'left')
    stamp, held = a.states['right']
    a.states['right'] = stamp - .65, held
    pending = n.gripper_pending
    n.gripper_pending = (*pending[:3], pending[3] - .79)
    left = grip(a.command + 1, a.regrasp)
    cls.on_gripper_state(n, 'left', left)
    assert a.waiting_for_support
    regrasp_fault(cls, n)
    assert a.recovery_count == 2
    assert sum(name == 'pause' for name, _ in sent) == 1
    # During the shared RS485 clear both feedback streams can go silent.
    a.recovery.started -= 1.89
    for side, (stamp, state) in a.states.items():
        a.states[side] = (stamp - 2., state)
    cls.tick(n)
    cls.on_gripper_state(n, 'left', left)
    cleared = grip(held.command_id, .021806)
    cleared.homed = True
    cleared.at_target = cleared.target_active = False
    cls.on_gripper_state(n, 'right', cleared)
    cls.tick(n)
    assert sent[-1][0] == 'right_gripper'
    reclamped = grip(held.command_id + 1, .01853, torque=True)
    reclamped.homed = True
    cls.on_gripper_state(n, 'right', reclamped)
    cls.tick(n)
    cls.on_gripper_state(n, 'left', left)
    assert n.state == 'next' and n.place_actions[0] == ('holder_release', 'right')
    for task in range(80, 110):
        step(cls, n, sent, task)
        if n.state == 'awaiting_second_target':
            break
    assert n.state == 'awaiting_second_target' and n.grasp_photo_ready


@pytest.mark.parametrize('owner', ['left', 'right'])
def test_external_clamp_continues_on_holding_output_without_current_confirmation(monkeypatch, owner):
    cls, n, sent, _ = mock_scene(monkeypatch, owner, 'front')
    helper = other(owner)
    for task in range(40):
        step(cls, n, sent, task)
        if n.place_step == ('holder_clamp', helper):
            break
    assert n.place_step == ('holder_clamp', helper)
    assert sent[-1][1].action == 6 and sent[-1][1].allow_empty
    arm, target, kind, when = n.gripper_pending
    n.gripper_pending = (arm, target, kind, when - .2)
    state = grip(n.alignment.command + 1, .02)
    state.at_target = False
    state.torque_cycle_completed = True
    cls.on_gripper_state(n, helper, state)
    assert n.state == 'next' and n.alignment.support_id == state.command_id
    assert n.alignment.check_support(n)
    step(cls, n, sent, 100)
    assert n.place_step == ('owner_release', owner)
    state.torque_cycle_completed = False
    cls.on_gripper_state(n, helper, state)
    assert n.state == 'fault'


@pytest.mark.parametrize('problem', ['none', 'moved', 'clear_timeout', 'regrip_fault', 'wrong_id', 'stop'])
@pytest.mark.parametrize('owner', ['left', 'right'])
def test_owner_overload_after_align_owner_recovers_before_turn(monkeypatch, problem, owner):
    cls, n, sent, reports = (photo2_right_scene(monkeypatch) if owner == 'right' else
                            mock_scene(monkeypatch, owner, 'front'))
    helper = other(owner)
    for task in range(40):
        step(cls, n, sent, task)
        if n.place_step == ('align_owner', owner):
            break
    step(cls, n, sent, 60)  # Completed align_owner, original plan is still queued.
    a = n.alignment
    assert n.state == 'next' and n.place_actions[0] == (f'plan_{owner}_turn', owner)
    original = n.workpiece_attachments[owner]
    old_id = a.states[owner][1].command_id
    fault = grip(old_id, .0218)
    fault.error_code, fault.enabled, fault.target_active = 128, False, False
    cls.on_gripper_state(n, owner, fault)
    assert n.state == 'alignment_recovery'
    assert not any(topic == 'pause' for topic, _ in sent)
    if problem == 'stop':
        cls.on_control_status(n, NS(data=json.dumps(dict(state='stopped', task_id='stop'))))
        assert n.state == 'fault'
        return
    if problem == 'clear_timeout':
        a.recovery.started -= 7.
        cls.tick(n)
        assert n.state == 'fault'
        return
    cleared = grip(old_id, .0218)
    cleared.homed, cleared.target_active, cleared.at_target = True, False, False
    cls.on_gripper_state(n, owner, cleared)
    cls.on_gripper_state(n, helper, grip(a.recovery.helper_id, 0.))
    if problem == 'moved':
        n.joints[helper] = (1.,)*7
    cls.tick(n)
    if problem == 'moved':
        assert n.state == 'fault'
        return
    assert sent[-1][0] == owner + '_gripper' and sent[-1][1].action == 7
    assert sent[-1][1].position_m == a.regrasp
    held = grip(old_id + (2 if problem == 'wrong_id' else 1), .026, True)
    held.homed = True
    if problem == 'none':
        held.torque_expanding = held.torque_cycle_completed = True
        held.position_m = .040
        held.at_target = held.current_limit_reached = held.holding_position = False
    if problem == 'regrip_fault':
        held.error_code, held.enabled = 128, False
    cls.on_gripper_state(n, owner, held)
    if problem in ('wrong_id', 'regrip_fault'):
        assert n.state == 'fault'
        return
    cls.tick(n)
    assert a.recovery is None and a.turn_grip_id == held.command_id
    assert n.place_step == (f'turn_{owner}_j5', owner)
    assert n.workpiece_attachments[owner] == original


@pytest.mark.parametrize('start_deg', [-60., -45.])
def test_large_right_owner_turn_uses_one_absolute_target(monkeypatch, start_deg):
    cls, n, sent, reports = photo2_right_scene(monkeypatch)
    a = n.alignment
    for task in range(40):
        step(cls, n, sent, task)
        if n.place_step == ('align_owner', 'right'):
            break
    step(cls, n, sent, 60)
    initial = list(n.joints['right'])
    initial[4] = math.radians(start_deg)
    a.owner_j5 = initial[4]
    n.joints['right'] = tuple(initial)
    n.rotations['right'] = quaternion_multiply(RIGHT_ZERO, yaw(initial[4]))
    for task in range(50):
        step(cls, n, sent, task)
        if n.place_step == ('turn_right_j5', 'right'):
            break
    assert n.place_step == a.turn_step
    assert abs(a.owner_j5 - math.radians(start_deg)) > math.pi / 2
    assert n.place_actions.count(a.turn_step) == 1 and not a.turn_points
    assert sent[-1][1].position[4] == pytest.approx(a.owner_j5)
    step(cls, n, sent, 80)
    step(cls, n, sent, 81)
    assert n.place_step == ('align_helper', 'left')
    assert sum(event == 'place_step_sent' and info['step'] == 'turn_right_j5'
               for event, info in reports) == 1


@pytest.mark.parametrize('owner', ['left', 'right'])
def test_torque_inner_regrasp_confirms_without_position_hold(monkeypatch, owner):
    cls, n, sent, _ = pending_alignment(monkeypatch, owner, 'owner_regrasp')
    assert sent[-1][1].action == 7 and sent[-1][1].allow_empty
    arm, target, kind, stamp = n.gripper_pending
    n.gripper_pending = (arm, target, kind, stamp - .2)
    feedback = grip(n.alignment.command + 1, .035)
    feedback.at_target = False
    feedback.torque_expanding = True
    feedback.torque_cycle_completed = False
    cls.on_gripper_state(n, owner, feedback)
    assert n.state == 'gripper_waiting'
    feedback.torque_cycle_completed = True
    feedback.torque_expanding = False
    cls.on_gripper_state(n, owner, feedback)
    assert n.state == 'gripper_waiting'  # A closing torque hold cannot confirm inner expansion.
    feedback.torque_expanding = True
    cls.on_gripper_state(n, owner, feedback)
    assert n.state == 'next'
    assert n.alignment.current_hold(feedback)


@pytest.mark.parametrize('kind', ['left_grasp', 'right_grasp', 'left_handover_grasp', 'right_direct_grasp', 'left_occluded_grasp',
                                  'right_occluded_grasp', 'place_handover_grasp_left',
                                  'place_handover_grasp_right', 'turn_left_regrasp', 'turn_right_regrasp'])
def test_all_inner_grip_steps_send_expansion_torque(monkeypatch, kind):
    cls, n, sent, _ = mock_scene(monkeypatch, 'left', 'front')
    side = 'right' if 'right' in kind else 'left'
    assert cls.send_gripper(n, side, .027, kind)
    assert sent[-1][1].action == 7 and sent[-1][1].allow_empty


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('bad', [[0.]*6, [0., 0., 0., float('nan'), 0., 0., 0.]])
def test_handover_return_pose_requires_seven_finite_angles(side, bad):
    values = params('workpiece_transition.yaml')
    values[f'{side}_handover_return_joints'] = bad
    with pytest.raises(ValueError, match=f'{side}_handover_return_joints'):
        Alignment(NS(declare_parameter=lambda key, default: NS(value=values[key])), list)
