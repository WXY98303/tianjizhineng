import json
import time
from types import SimpleNamespace as NS

import pytest
from test_a2 import make_scene, payload


@pytest.mark.parametrize('side,sign', [('left', 1), ('right', -1)])
@pytest.mark.parametrize('flow,y,current_y,gap,limit,shift', [
    ('A1', .1899191, 0., .15, .10, .0399191),
    ('A1', .15, 0., .15, .10, 0.),
    ('A1', .14, 0., .15, .10, -.01),
    ('A1', -.20, 0., .15, .10, -.10),
    ('A1', .20, .07, .15, .10, -.02),
    ('A1', -.102239, 0., .15, .10, -.10),
    ('A1', -.084624, 0., .15, .10, -.10),
    ('A1', .015654, 0., .15, .10, -.10),
    ('A2', .10, 0., .15, .10, -.05),
    ('A3', .35, .24, .15, .10, -.04),
    ('A2', .23, .03, .15, .10, .05),
    ('A2', .20, 0., .12, .04, .04),
    ('A3', .35, 0., .15, .10, .10),
    ('A3', .35, 0., .15, 0., 0.),
])
@pytest.mark.parametrize('dx', [0., .04])
def test_before_grasp_xy(monkeypatch, side, sign, flow, y, current_y, gap, limit, shift, dx):
    node, scene, sent, reports = make_scene(monkeypatch, side)
    scene.workpiece_range = dict(x_min=.46, x_max=.94, y_min=-.25, y_max=.25)
    scene.body_x_distance_m = .70
    scene.body_y_distance_m = gap
    scene.body_y_max_shift_m = limit
    scene.grasp_process = 'grasp'
    data = json.loads(payload(side, tilt=10. if flow == 'A1' else 60.))
    data['position2'].update(x=.75+dx, y=y*sign)
    scene.queue = json.dumps(data).encode()
    pose = NS(position=NS(x=.05, y=current_y*sign, z=.65), orientation=NS(x=0.,y=0.,z=0.,w=1.))
    scene.body_pose_feedback = NS(pose=pose), time.monotonic()
    scene.send_body_shift = lambda: node.send_body_shift(scene)
    scene.send_body_pre_grasp = lambda arm: scene.send_body_shift()
    scene.send_next = lambda: sent.append('arm')
    node.tick(scene)
    assert scene.grasp_flow == flow
    if not (dx or shift):
        assert sent == ['arm']
        return
    assert len(sent) == 1 and sent[0][0] == 'body_pose'
    target = sent[0][1].pose
    assert target.position.x == pytest.approx(.05+dx)
    assert target.position.y == pytest.approx((current_y+shift)*sign)
    assert target.position.z == pose.position.z and target.orientation == pose.orientation
    assert reports[-1][1]['shift_y_m'] == pytest.approx(shift*sign)
    node.on_control_status(scene, NS(data=json.dumps(dict(state='completed', task_id='shift'))))
    scene.next_at = 0.
    node.tick(scene)
    assert sent[-1] == 'arm'


@pytest.mark.parametrize('index', [0, 1])
def test_a1_retry_x_replans_without_repeating_y_or_sending_no(monkeypatch, index):
    node, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.body_x_distance_m = .70
    scene.workpiece_range = dict(x_min=.46, x_max=.94, y_min=-.25, y_max=.25)
    scene.grasp_process = 'grasp'
    data = json.loads(payload('left', tilt=10.))
    data['position2'].update(x=.75, y=.20)
    scene.queue = json.dumps(data).encode()
    pose = NS(position=NS(x=.05, y=.05, z=.65), orientation=NS(x=0.,y=0.,z=0.,w=1.))
    scene.body_pose_feedback = NS(pose=pose), time.monotonic()
    scene.send_body_shift = lambda: node.send_body_shift(scene)
    scene.a1_rank_candidates = True
    scene.a1_rank_publishers = {'left': NS(get_subscription_count=lambda: 1,
                                           publish=lambda m: sent.append(('rank', json.loads(m.data))))}
    scene.get_clock = lambda: NS(now=lambda: NS(to_msg=lambda: NS(sec=1,nanosec=0)))
    node.tick(scene)
    assert sent[-1][1]['a1_retry_x_m'] == pytest.approx([.10, 0.])
    node.on_control_status(scene, NS(data=json.dumps(dict(state='rejected', task_id='initial',
        terminal=True, reason='No feasible A1 orientation: arm0 IK failed', a1_retry_index=index))))
    scene.next_at = 0.
    node.tick(scene)
    assert [s[0] for s in sent] == ['rank', 'body_pose']
    target = sent[-1][1].pose
    assert target.position.x == pytest.approx([.10, 0.][index])
    assert target.position.y == pytest.approx(.05)
    scene.body_pose_feedback = NS(pose=target), time.monotonic()
    node.on_control_status(scene, NS(data=json.dumps(dict(state='completed', task_id='shift'))))
    scene.next_at = 0.
    node.tick(scene)
    assert sent[-1][0] == 'rank'
    assert sent[-1][1]['a1_position2_tip'] == sent[0][1]['a1_position2_tip']
    assert sent[-1][1].get('a1_retry_x_m', []) == pytest.approx([0.] if index == 0 else [])
    assert not any(name == 'grasp_failure_recorded' for name, _ in reports)


def test_photo2_retry_respects_original_forward_limit(monkeypatch):
    node, scene, sent, _ = make_scene(monkeypatch, 'right')
    scene.body_x_distance_m = .70
    scene.body_x_max_forward_m = .22
    scene.workpiece_range = dict(x_min=.46, x_max=.94, y_min=-.25, y_max=.25)
    scene.grasp_process = 'grasp'
    data = json.loads(payload('right', tilt=37.29))
    data['position2'].update(x=.922461, y=-.085592, z=.351826)
    scene.grasp_tilt_threshold_deg = 45.
    scene.queue = json.dumps(data).encode()
    pose = NS(position=NS(x=.050015, y=0., z=.65), orientation=NS(x=0.,y=0.,z=0.,w=1.))
    scene.body_pose_feedback = NS(pose=pose), time.monotonic()
    scene.send_body_shift = lambda: node.send_body_shift(scene)
    scene.send_body_pre_grasp = lambda arm: scene.send_body_shift()
    node.tick(scene)
    assert scene.grasp_flow == 'A1'
    assert sent[-1][1].pose.position.x == pytest.approx(.222461)
    assert len(scene.a1_retry_x) == 1
    assert scene.a1_retry_x[0] == pytest.approx((.75, .172461))
