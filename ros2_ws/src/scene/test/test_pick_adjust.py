import json
import math
import time
from types import SimpleNamespace as NS

import pytest
from scene.geometry import quaternion_multiply, radial_pick_candidates, radial_pick_orientation, rotate_vector
from test_a2 import advance, make_scene, payload


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('outside', [False, True])
@pytest.mark.parametrize('back', [False, True])
@pytest.mark.parametrize('raw_x', [.49, .60, .81])
@pytest.mark.parametrize('outcome', ['held', 'empty', 'lost'])
def test_pick_adjust(monkeypatch, side, outside, back, outcome, raw_x):
    node, s, sent, reports = make_scene(monkeypatch, side, second=True)
    height, depth, width = (.030, .005, .040) if back else (.040, .010, .050)
    if outcome == 'empty':
        height, depth, width = .025, .007, .036
        prefix = ('a3' if outside else 'a2') + ('_back_pick_' if back else '_front_pick_')
        setattr(s, prefix + 'hover_height_m', height)
        setattr(s, prefix + 'depth_m', depth)
        setattr(s, prefix + 'opening_m', width)
    previous = s.attached_workpiece
    s.grasp_process = 'grasp'
    s.allow_tool_z_rotation = True
    s.workpiece_range = dict(x_min=.46, x_max=.94, y_min=-.25, y_max=.25)
    s.get_clock = lambda: NS(now=lambda: NS(nanoseconds=10**9, to_msg=lambda: NS(sec=1, nanosec=0)))
    s.elbow_target_publishers = {side: NS(get_subscription_count=lambda: 1,
                                          publish=lambda m: sent.append(('line', m)))}
    data = json.loads(payload(side, '无遮挡背面' if back else '无遮挡正面'))
    data['position2']['x'] = raw_x
    if outside:
        data['position2']['y'] *= 2
    s.queue = json.dumps(data).encode()
    node.tick(s)
    small = back
    radius = .04 if small else .081
    z = .5 + radius * math.sin(math.pi / 3)
    assert [t[3][2] for t in s.targets] == pytest.approx([z + height, z - depth])
    assert all(t[3][1] == pytest.approx(data['position2']['y'] + radius / 2) for t in s.targets)
    opens = []
    for task in range(40):
        if s.post_grasp_targets and s.post_grasp_targets[0][0].endswith('_pick_body_translate'):
            s.body_pose_feedback = (NS(pose=NS(position=NS(x=.15, y=-.02, z=.60),
                orientation=NS(x=0., y=.6, z=0., w=.8))), time.monotonic())
        if s.state == 'waiting' and s.gripper_pending:
            assert [item[0] for item in sent[-2:]] == [side + '_joints', side + '_gripper']
            assert sent[-1][1].position_m == 0.
            if back:  # Arm completes first.
                advance(node, s, task)
                assert s.state == 'gripper_waiting'
                continue
        if s.gripper_pending:
            arm, target, step, stamp = s.gripper_pending
            assert sent[-1][1].action == (6 if step.endswith('_pick_close') else 0)
            opens.append(target)
            s.gripper_pending = (arm, target, step, stamp - 1.)
            msg = NS(stamp=NS(sec=1, nanosec=0), valid=True, enabled=True, error_code=0, command_id=len(opens),
                     position_m=target, target_position_m=target, at_target=True,
                     target_active=True, current_limit_reached=False, holding_position=False)
            if step.endswith('_pick_release'):
                assert s.state == 'gripper_waiting'
                msg.position_m = width / 2
                node.on_gripper_state(s, side, msg)
                assert s.state == 'gripper_waiting'
                msg.position_m = width
            if step.endswith('_pick_close'):
                msg.position_m = .008
                node.on_gripper_state(s, side, msg)
                assert s.state == 'gripper_waiting'
                if outcome == 'empty':
                    msg.position_m = -.002777
                    msg.torque_cycle_completed = True
                else:
                    msg.torque_holding = True
                    msg.position_m = msg.target_position_m = .018
                    msg.at_target = False
            node.on_gripper_state(s, side, msg)
            if step.endswith('_pick_reset') and not back:
                assert s.state == 'waiting'
        else:
            if s.state == 'next' and s.post_grasp_targets and s.post_grasp_targets[0][0].endswith('_pick_translate'):
                previous_lift = sent[-1][1]
                if outside:
                    xyz = json.loads(previous_lift.data)['position']
                    q = json.loads(previous_lift.data)['orientation']
                    pose = NS(position=NS(**dict(zip('xyz', xyz))), orientation=NS(**dict(zip('xyzw', q))))
                else:
                    pose = previous_lift.pose
                s.current_arm_pose = lambda arm: NS(pose=pose)
            if outcome == 'lost' and s.state == 'next' and s.post_grasp_targets and s.post_grasp_targets[0][0].endswith('_pick_lift'):
                msg.torque_holding = msg.target_active = False
                msg.position_m = .034976
                node.on_gripper_state(s, side, msg)
            advance(node, s, task)
        if s.grasp_photo_ready:
            break
    if outcome == 'lost':
        assert any(event == 'pick_continue_without_hold' and info['step'] == side + '_pick_lift'
                   for event, info in reports)
    assert s.repeated_pick_guard.count == 1
    assert opens == [width, 0., width, 0.]
    assert s.grasp_photo_ready and s.state == 'awaiting_second_target'
    assert s.attached_workpiece == previous
    names = [item[0] for item in sent]
    line = 'line' if outside else side + '_pose'
    assert names == ([side + '_joints', line] if outside else [side + '_ptp']) + [
        side + '_gripper', line, side + '_gripper', line,
        *([line] if raw_x != .60 else []), 'body_pose', side + '_gripper',
        side + '_joints', side + '_gripper', 'body_pose', 'mqtt']
    lift = sent[-8][1] if raw_x != .60 else sent[-7][1]
    body = sent[-6][1].pose
    assert (body.position.x, body.position.y, body.position.z) == pytest.approx((.15, -.02 + s.pick_lift_offset[1], .60))
    assert (body.orientation.y, body.orientation.w) == pytest.approx((.6, .8))
    assert (json.loads(lift.data)['position'][2] if outside else lift.pose.position.z) == pytest.approx(.45)
    def xyz(msg):
        return json.loads(msg.data)['position'] if outside else [getattr(msg.pose.position, key) for key in 'xyz']
    assert xyz(lift)[:2] == pytest.approx((.6, .15))
    dx, dy, _ = s.pick_lift_offset
    if dx:
        translation = sent[-7][1]
        assert xyz(translation) == pytest.approx((xyz(lift)[0] + dx, xyz(lift)[1], xyz(lift)[2]))
    approach, descent = (sent[1][1], sent[3][1]) if outside else (sent[0][1], sent[2][1])
    def orientation(msg):
        if outside:
            return json.loads(msg.data)['orientation']
        return [getattr(msg.pose.orientation, axis) for axis in 'xyzw']

    if outside:
        for msg in (approach, descent, lift, *([translation] if dx else [])):
            assert json.loads(msg.data)['y_constraint']['mode'] == 'a3_pick_tip_only'
    q = orientation(approach)
    assert orientation(descent) == pytest.approx(q)
    assert abs(rotate_vector(q, (1., 0., 0.))[1]) == pytest.approx(1.)
    assert rotate_vector(q, (0., 0., 1.)) == pytest.approx((0., 0., -1.))


@pytest.mark.parametrize('tilt', [35, 90, 135])
def test_radial_jaws_ignore_local_spin(tilt):
    half = math.radians(tilt)/2
    yaw = (0., 0., math.sin(.31), math.cos(.31))
    q = quaternion_multiply(yaw, (math.sin(half), 0., 0., math.cos(half)))
    q = quaternion_multiply(q, (0., 0., .6, .8))
    choices = radial_pick_candidates(radial_pick_orientation(q))
    assert [abs(math.remainder(angle, 180.)) for angle, _ in choices] == [0., 0.] + [5.]*4 + [10.]*4
    assert len(set(angle for angle, _ in choices)) == 10
    for angle, pose in choices:
        x, y, z = rotate_vector(pose, (1., 0., 0.))
        assert abs(-math.sin(.62)*x + math.cos(.62)*y) == pytest.approx(abs(math.cos(math.radians(angle))))
        assert z == pytest.approx(0.)


def test_a3_retries_only_unexecuted_approach_and_locks_descent(monkeypatch):
    node, s, sent, reports = make_scene(monkeypatch, 'left', second=True)
    s.grasp_process = 'grasp'
    s.allow_tool_z_rotation = True
    s.workpiece_range = dict(x_min=.46, x_max=.94, y_min=-.25, y_max=.25)
    s.get_clock = lambda: NS(now=lambda: NS(nanoseconds=10**9, to_msg=lambda: NS(sec=1, nanosec=0)))
    s.elbow_target_publishers = {'left': NS(get_subscription_count=lambda: 1,
                                            publish=lambda msg: sent.append(('line', msg)))}
    data = json.loads(payload('left'))
    data['position2']['y'] = .30
    s.queue = json.dumps(data).encode()
    node.tick(s)
    angles = []
    for task in range(40):
        if getattr(s, 'a3_motion_pending', False):
            q = json.loads(sent[-1][1].data)['orientation']
            if s.a3_stage == 'descend':
                assert q == pytest.approx(locked)
                assert angles == pytest.approx([0.]*2 + [5.]*4 + [10.], abs=1e-5)
                return
            angles.append(math.degrees(math.acos(min(1., abs(rotate_vector(q, (1., 0., 0.))[1])))))
            if len(angles) < 7:
                node.on_control_status(s, NS(data=json.dumps(dict(
                    state='rejected', task_id=f'ik-{task}', reason='arm0 no legal IK'))))
                assert s.state == 'next' and not s.post_grasp_targets
                continue
            locked = q
        if s.gripper_pending:
            arm, target, step, stamp = s.gripper_pending
            s.gripper_pending = (arm, target, step, stamp - 1.)
            node.on_gripper_state(s, arm, NS(stamp=NS(sec=1, nanosec=0), valid=True, enabled=True,
                error_code=0, command_id=1, position_m=target, target_position_m=target, at_target=True,
                target_active=True, current_limit_reached=False, holding_position=False))
            continue
        advance(node, s, task)
    pytest.fail('No locked A3 descent')


@pytest.mark.parametrize('side,label,center,q,down_mm', [
    ('left', '无遮挡背面', (0.5865800313626551, 0.1203257835477697, 0.2779767046556047),
     (-0.2098250419620785, 0.06091336055734953, 0.4994155731708577, 0.8383597673705754),
     (595.697, 85.312, 290.033)),
    ('right', '有遮挡背面', (0.8358474746685375, 0.034929531516201644, 0.3433990891942936),
     (0.5228095082328752, 0.7924571869636207, 0.1264277102136097, 0.287572354410413),
     (867.496, 29.53, 362.258)),
    ('right', '有遮挡背面', (0.8361587922917191, 0.035191937165483515, 0.34318364291574477),
     (0.5242095291638952, 0.7922482926070764, 0.1224254216532681, 0.2873308694309732),
     (867.825, 29.372, 361.92)),
])
def test_back_pick_from_logged_measurements(monkeypatch, side, label, center, q, down_mm):
    node, s, _, reports = make_scene(monkeypatch, side, second=side == 'right')
    s.grasp_process = 'grasp'
    s.grasp_tilt_threshold_deg = 25.
    s.central_grasp_right_heading_min_deg = 200.
    s.central_grasp_right_heading_max_deg = 340.
    s.workpiece_range = dict(x_min=.44, x_max=.96, y_min=-.25, y_max=.25)
    data = json.loads(payload(side, label))
    data['position2'] = dict(zip('xyz', center))
    data['orientation'] = dict(zip('xyzw', q))
    s.queue = json.dumps(data).encode()
    node.tick(s)
    plan = next(info for event, info in reports if event == 'adjust_pick_planned')
    assert plan['flow'] == 'A2' and plan['diameter_m'] == .08
    assert plan['opening_m'] == .04
    assert [v*1000 for v in plan['down_m']] == pytest.approx(down_mm, abs=.001)
    assert plan['hover_m'][2] - plan['down_m'][2] == pytest.approx(.035)


@pytest.mark.parametrize('problem', ['stale', 'invalid', 'disabled', 'fault', 'wrong_id'])
@pytest.mark.parametrize('step', ['right_pick_lift', 'right_pick_translate', 'right_pick_body_translate', 'right_pick_body_x_translate'])
def test_empty_pick_still_requires_healthy_current_command(monkeypatch, problem, step):
    node, s, _, _ = make_scene(monkeypatch, 'right', second=True)
    s.pick_side, s.pick_opening, s.pick_hold_id = 'right', .04, 42
    s.get_clock = lambda: NS(now=lambda: NS(nanoseconds=10**9))
    s.post_grasp_targets = [(step, 'cartesian', None, None)]
    node.on_gripper_state(s, 'right', NS(
        stamp=NS(sec=int(problem != 'stale'), nanosec=0),
        valid=problem != 'invalid', enabled=problem != 'disabled',
        error_code=128 if problem == 'fault' else 0,
        command_id=43 if problem == 'wrong_id' else 42))
    assert not node.send_post_grasp_next(s)
    assert s.state == 'fault' and not s.post_grasp_targets


@pytest.mark.parametrize('raw_x,expected_x', [(.49, .10), (.50, .10), (.70, 0.), (.80, -.10), (.81, -.10)])
@pytest.mark.parametrize('raw_y', [-.151, -.15, -.149, -.051, -.05, 0., .05, .051, .149, .15, .151])
def test_pick_offset_uses_original_position2_boundaries(monkeypatch, raw_x, expected_x, raw_y):
    node, s, sent, _ = make_scene(monkeypatch, 'left')
    s.grasp_process = 'grasp'
    s.central_grasp_y_min_m, s.central_grasp_y_max_m = 1., -1.
    data = json.loads(payload('left'))
    data['position2'].update(x=raw_x, y=raw_y)
    s.queue = json.dumps(data).encode()
    node.tick(s)
    expected_y = (.07 if s.pick_side == 'left' else -.07) if abs(raw_y) <= .05 else 0.
    if raw_y >= .15 and s.pick_side == 'left':
        expected_y = -.07
    elif raw_y <= -.15 and s.pick_side == 'right':
        expected_y = .07
    assert s.pick_lift_offset == pytest.approx((expected_x, expected_y, .05))


@pytest.mark.parametrize('missing', [True, False])
@pytest.mark.parametrize('step', ['left_pick_body_translate', 'left_pick_body_x_translate'])
def test_body_pick_translation_requires_fresh_body_pose(monkeypatch, missing, step):
    node, s, _, _ = make_scene(monkeypatch, 'left')
    s.pick_lift_offset, s.pick_hold_id = (0., .07, .05), 42
    s.pick_feedback = (time.monotonic(), NS(command_id=42, target_active=True, torque_holding=True))
    s.post_grasp_targets = [(step, 'body_pose', None, None)]
    s.body_pose_feedback = None if missing else (NS(), time.monotonic() - 1.)
    assert not node.send_post_grasp_next(s)
    assert s.state == 'fault' and not s.post_grasp_targets


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('dx', [-.10, .10])
@pytest.mark.parametrize('status,reason,moved', [
    ('rejected', 'arm1 IK failed: -1011; no continuous legal IK', False),
    ('rejected', 'no control subscriber', False),
    ('fault', 'arm1 IK failed', False),
    ('stopped', 'arm1 IK failed', False),
    ('rejected', 'arm1 IK failed', True),
])
def test_pick_x_ik_fallback_to_body(monkeypatch, side, dx, status, reason, moved):
    node, s, sent, _ = make_scene(monkeypatch, side)
    s.pick_lift_offset = (dx, .07, .05)
    s.pick_hold_id = 42
    s.pick_feedback = (time.monotonic(), NS(command_id=42, target_active=True, torque_holding=True))
    s.post_grasp_targets = [(f'{side}_pick_translate', 'cartesian', None, None),
                            (f'{side}_pick_body_translate', 'body_pose', None, None),
                            (f'{side}_pick_release', 'gripper', .04, None)]
    s.state, s.saw_motion = 'waiting', moved
    s.waiting_task_id = 'arm-x'
    node.on_control_status(s, NS(data=json.dumps(dict(state=status, task_id='arm-x', reason=reason))))
    if status != 'rejected' or moved or 'IK' not in reason:
        assert s.state == 'fault' and not s.post_grasp_targets
        return
    assert s.state == 'next' and s.post_grasp_targets[0][0] == side + '_pick_body_x_translate'
    s.body_pose_feedback = (NS(pose=NS(position=NS(x=.15, y=-.02, z=.60),
        orientation=NS(x=0., y=.6, z=0., w=.8))), time.monotonic())
    assert node.send_post_grasp_next(s)
    assert sent[-1][0] == 'body_pose'
    pose = sent[-1][1].pose
    assert (pose.position.x, pose.position.y, pose.position.z) == pytest.approx((.15 + dx, -.02, .60))
    assert (pose.orientation.y, pose.orientation.w) == pytest.approx((.6, .8))
    node.on_control_status(s, NS(data=json.dumps(dict(state='completed', task_id='body-x'))))
    assert s.state == 'next' and s.post_grasp_targets[0][0] == side + '_pick_body_translate'


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('label', ['无遮挡背面', '有遮挡背面'])
@pytest.mark.parametrize('angle,diameter', [(69.999, .08), (70., .08), (70.001, .162),
                                          (90., .162), (109.999, .162), (110., .08), (110.001, .08)])
def test_a2_back_circle_switch_by_axis_tilt(monkeypatch, side, label, angle, diameter):
    node, s, _, reports = make_scene(monkeypatch, side)
    s.grasp_process = 'grasp'
    s.a2_back_pick_depth_m = .007
    data = json.loads(payload(side, label))
    half = math.radians(angle) / 2
    data['orientation'] = dict(x=math.sin(half), y=0., z=0., w=math.cos(half))
    s.queue = json.dumps(data).encode()
    node.tick(s)
    plan = next(info for event, info in reports if event == 'adjust_pick_planned')
    assert (s.a2_pick_alternatives is not None) == (min(angle,180-angle) < 70.)
    assert plan['flow'] == 'A2' and plan['diameter_m'] == diameter
    center = data['position2']
    expected_z = center['z'] + diameter / 2 * abs(math.sin(math.radians(angle)))
    assert plan['edge_m'][2] == pytest.approx(expected_z)
    assert plan['down_m'][2] == pytest.approx(expected_z - .007)
    assert plan['hover_m'][2] == pytest.approx(expected_z + .03)
    assert plan['opening_m'] == .04


def test_a2_back_circle_threshold_override(monkeypatch):
    node, s, _, reports = make_scene(monkeypatch, 'left')
    s.grasp_process = 'grasp'
    s.a2_back_large_circle_tilt_threshold_deg = 55.
    s.queue = payload('left', '无遮挡背面', tilt=60.)
    node.tick(s)
    assert next(info for event, info in reports if event == 'adjust_pick_planned')['diameter_m'] == .162




def test_a3_back_circle_stays_small_at_90_degrees(monkeypatch):
    node, s, _, reports = make_scene(monkeypatch, 'left')
    s.grasp_process = 'grasp'
    s.workpiece_range = dict(x_min=.46, x_max=.94, y_min=-.25, y_max=.25)
    data = json.loads(payload('left', '无遮挡背面', tilt=90.))
    data['position2']['y'] = .40
    s.queue = json.dumps(data).encode()
    node.tick(s)
    plan = next(info for event, info in reports if event == 'adjust_pick_planned')
    assert plan['flow'] == 'A3' and plan['diameter_m'] == .08

@pytest.mark.parametrize('side', ['left','right'])
@pytest.mark.parametrize('stage', [0,1])
@pytest.mark.parametrize('label', ['有遮挡背面','无遮挡背面'])
def test_a2_back_four_edges(monkeypatch,side,stage,label):
    node,s,sent,reports=make_scene(monkeypatch,side,second=True)
    s.grasp_process='grasp'
    s.queue=payload(side,label,tilt=60.)
    node.tick(s)
    plan=next(info for event,info in reports if event=='adjust_pick_planned')
    s.state='waiting'
    s.target_index=stage
    s.targets=s.targets[stage:]
    s.saw_motion=False
    s.yaw_candidates=[(0.,s.targets[0][2])]
    s.yaw_index=0
    def reject(task):
        node.on_control_status(s, NS(data=json.dumps(dict(state='rejected',task_id=task,
            reason='arm0 IK failed: -1010'))))
    if stage == 0:
        s.a1_ranking_pending=True
        node.on_control_status(s,NS(data=json.dumps(dict(state='rejected',task_id='high',
            reason='No feasible A2 orientation (arm0 IK/path): arm0 IK failed: -1010'))))
    else:
        s.position1_tip=plan['hover_m']
        s.position1_solution=s.yaw_candidates[0]
        s.pick_open_id=42
        reject('high')
    low=tuple(2*c-h for c,h in zip(plan['center_m'],plan['edge_m']))
    assert reports[-1][0]=='a2_back_low_fallback'
    z=plan['hover_m'][2] if stage else low[2]+.03
    assert s.targets[0][3]==pytest.approx((*low[:2],z))
    assert s.targets[1][3]==pytest.approx((*low[:2],low[2]-.005))
    assert s.target_index==stage and s.state=='next' and not s.post_grasp_targets
    node.send_next(s)
    if stage:
        assert sent[-1][0]==side+'_pose'
        node.on_control_status(s,NS(data=json.dumps(dict(state='completed',task_id='cross'))))
        assert s.state=='next' and s.target_index==1 and s.pick_open_id==42
        node.send_next(s)
        assert [x[0] for x in sent[-2:]]==[side+'_pose']*2
    else:
        assert sent[-1][0]==side+'_ptp'
    reject('low')
    center = plan['center_m']
    dx, dy, _ = plan['jaw_axis_xyz']
    for name, sign in [('side_plus', 1), ('side_minus', -1)]:
        assert reports[-1][0] == f'a2_back_{name}_fallback'
        x, y, z = center
        point = (x-sign*.04*dy, y+sign*.04*dx, z)
        assert reports[-1][1]['edge_m'] == pytest.approx(point)
        assert s.targets[-1][3] == pytest.approx((*point[:2], z-.005))
        assert rotate_vector(s.targets[0][2], (1.,0.,0.)) == pytest.approx((-dy,dx,0.))
        assert s.target_index == stage and not s.post_grasp_targets
        node.send_next(s)
        if stage:
            assert s.yaw_candidates[0][1] == s.targets[0][2]
        reject(name)
    assert s.post_grasp_targets[0][0]==side+'_ik_recovery_pre'
    assert s.ik_recovery_wait_state=='awaiting_second_target'


def test_a2_direct_low_hover_lifts_before_side_crossing(monkeypatch):
    node, s, sent, reports = make_scene(monkeypatch, 'left', second=True)
    s.grasp_process = 'grasp'
    s.queue = payload('left', '无遮挡背面', tilt=60.)
    node.tick(s)
    high_z = s.targets[0][3][2]
    _, low, q, height, *_ = s.a2_pick_alternatives.pop(0)
    s.position1_tip = (*low[:2], low[2]+height)
    s.position1_solution = (0., q)
    s.pick_open_id = 42
    s.state = 'waiting'
    s.target_index = 1
    s.saw_motion = False
    s.yaw_candidates = [s.position1_solution]
    s.yaw_index = 0
    node.on_control_status(s, NS(data=json.dumps(dict(state='rejected', task_id='low',
        reason='arm0 IK failed: -1010'))))
    lift, cross, down = s.targets
    assert lift[3] == pytest.approx((*low[:2], high_z))
    assert cross[3] == pytest.approx((*down[3][:2], high_z))
    for task, target in [('lift', lift), ('cross', cross)]:
        node.send_next(s)
        assert s.yaw_candidates[0][1] == target[2]
        node.on_control_status(s, NS(data=json.dumps(dict(state='completed', task_id=task))))
        assert s.position1_tip == target[3] and s.pick_open_id == 42
    node.send_next(s)
    assert s.yaw_candidates[0][1] == cross[2]
    assert s.targets == [down] and not s.a2_low_crossing
