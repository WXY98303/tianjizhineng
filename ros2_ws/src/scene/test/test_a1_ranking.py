import json
from types import SimpleNamespace
import pytest
from test_outside_elbow import make_scene
from scene.geometry import tool_z_rotations


@pytest.mark.parametrize('side',['left','right'])
@pytest.mark.parametrize('constrained',[False,True])
def test_ranked_approach_feedback_locks_selected_pose_for_descent(monkeypatch,side,constrained):
    VisionTargets,scene,sent,_=make_scene(monkeypatch,side)
    scene.a1_rank_candidates=True;scene.allow_tool_z_rotation=True;scene.grasp_flow='A1'
    scene.outside_elbow_grasp=constrained;scene.outside_grasp_done=True
    scene.elbow_position2_y_m=.35 if side=='left' else -.35
    scene.a1_rank_publishers={side:SimpleNamespace(get_subscription_count=lambda:1,
        publish=lambda m:sent.append(('ranked',m)))}
    q=(0.,0.,0.,1.);scene.yaw_candidates=None
    scene.targets=[(side,(.6,.1,.5),q,(.6,.1,.7)),(side,(.6,.1,.4),q,(.6,.1,.6))]
    scene.target_index=0;scene.position1_solution=None
    scene.save_record=lambda *args:None
    scene.last_rotation_file='unused';scene.tool_z_angle_file='unused'
    VisionTargets.send_next(scene)
    data=json.loads(sent[-1][1].data)
    assert data['constrained'] is constrained and len(data['candidates'])==24
    assert data.get('y_constraint') == ({'mode': 'a1_tip_only'} if constrained else None)
    assert data['position']==[.6,.1,.5] and data['orientation']==list(q)
    assert data['a1_position2_tip']==[.6,.1,.6]
    chosen=next(c for c in data['candidates'] if c['yaw_deg']==30.)
    choice={**chosen,'score':.1}
    VisionTargets.on_control_status(scene,SimpleNamespace(data=json.dumps({'state':'running','task_id':'rank','a1_choice':choice})))
    VisionTargets.on_control_status(scene,SimpleNamespace(data=json.dumps({'state':'completed','task_id':'rank','a1_choice':choice})))
    assert not scene.a1_ranking_pending
    assert scene.position1_solution[0]==30.
    assert scene.position1_goal[2]==pytest.approx(chosen['orientation'])
    assert scene.target_index==1
    scene.elbow_target_publishers={side:SimpleNamespace(get_subscription_count=lambda:1,
        publish=lambda m:sent.append(('constrained',m)))}
    scene.yaw_candidates=None
    VisionTargets.send_next(scene)
    if constrained:
        assert json.loads(sent[-1][1].data)['y_constraint'] == {'mode': 'a1_tip_only'}
        actual=json.loads(sent[-1][1].data)['orientation']
    else:actual=[getattr(sent[-1][1].pose.orientation,a) for a in 'xyzw']
    assert actual==pytest.approx(chosen['orientation'])


def test_missing_selected_orientation_never_advances_scene(monkeypatch):
    VisionTargets,scene,_,_=make_scene(monkeypatch,'left')
    scene.state='waiting';scene.a1_ranking_pending=True;scene.last_task_id='old';scene.waiting_task_id=None
    scene.yaw_candidates=list(tool_z_rotations((0.,0.,0.,1.)))
    scene.targets=[('left',(.6,.1,.5),(0.,0.,0.,1.),(.6,.1,.7))];scene.target_index=0
    VisionTargets.on_control_status(scene,SimpleNamespace(data=json.dumps({'state':'completed','task_id':'rank'})))
    assert scene.state=='fault' and scene.target_index==0 and len(scene.targets)==1

@pytest.mark.parametrize('side', ['left','right'])
def test_ordinary_a2_ranks_only_approach_and_locks_choice(monkeypatch,side):
    from test_a2 import make_scene, payload, advance
    node,scene,sent,reports=make_scene(monkeypatch,side)
    scene.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(
        to_msg=lambda:SimpleNamespace(sec=1,nanosec=0)))
    scene.a2_rank_candidates=True
    scene.allow_tool_z_rotation=True
    scene.a1_rank_publishers={side:SimpleNamespace(get_subscription_count=lambda:1,
        publish=lambda m:sent.append(('ranked',m)))}
    scene.queue=payload(side,tilt=60.)
    node.tick(scene)
    advance(node,scene,'gripper')
    advance(node,scene,'approach')
    data=json.loads(sent[-1][1].data)
    assert len(data['candidates'])==24 and data['rank_flow']=='A2'
    assert not data['constrained']
    assert 'a2_waypoints' not in data
    assert data['position']==list(scene.targets[0][1])
    chosen=next(c for c in data['candidates'] if c['yaw_deg']==30.)
    for state in ['running','completed']:
        node.on_control_status(scene,SimpleNamespace(data=json.dumps(
            {'state':state,'task_id':'a2-rank','a1_choice':{**chosen,'score':.1}})))
    assert scene.position1_solution[0]==30.
    assert any(event=='a2_candidate_selected' for event,_ in reports)
    for index in range(1,8):
        scene.yaw_candidates=None
        node.send_next(scene)
        message=sent[-1][1]
        assert tuple(getattr(message.pose.orientation,a) for a in 'xyzw')==pytest.approx(chosen['orientation'])
        node.on_control_status(scene,SimpleNamespace(data=json.dumps(
            {'state':'completed','task_id':f'a2-step-{index}'})))
    assert not scene.targets

@pytest.mark.parametrize('side', ['left','right'])
def test_no_complete_a2_candidate_recovers_without_trying_partial_path(monkeypatch,side):
    from test_a2 import make_scene
    node,scene,sent,reports=make_scene(monkeypatch,side)
    scene.retryable_ik_rejection=node.retryable_ik_rejection
    scene.a1_ranking_pending=True
    scene.grasp_flow='A2'
    scene.saw_motion=False
    scene.yaw_candidates=list(tool_z_rotations((0.,0.,0.,1.)))
    scene.yaw_index=0
    scene.state='waiting'
    scene.targets=[(side,(.6,.1,.5),(0.,0.,0.,1.),(.6,.1,.7))]*8
    node.on_control_status(scene,SimpleNamespace(data=json.dumps({
        'state':'rejected','task_id':'no-full-a2',
        'reason':'No feasible A2 orientation (arm0 IK/path): joint2 exceeds limits'})))
    assert not sent and not scene.targets and not scene.a1_ranking_pending
    assert scene.state=='next'
    assert [step[0] for step in scene.post_grasp_targets]==[
        side+'_ik_recovery_pre','ik_recovery_body_photo']


@pytest.mark.parametrize('side',['left','right'])
@pytest.mark.parametrize('second',[False,True])
def test_a1_preflight_rejection_returns_to_photo_before_no(monkeypatch,side,second):
    node,scene,sent,reports=make_scene(monkeypatch,side,second)
    scene.a1_ranking_pending=True;scene.grasp_flow='A1';scene.saw_motion=False
    scene.target_index=0;scene.yaw_candidates=list(tool_z_rotations((0.,0.,0.,1.)))
    scene.yaw_index=0;scene.state='waiting'
    scene.targets=[(side,(.6,.1,.5),(0.,0.,0.,1.),(.6,.1,.7))]*2
    attachments=dict(scene.workpiece_attachments)
    node.on_control_status(scene,SimpleNamespace(data=json.dumps({
        'state':'rejected','task_id':'preflight-failed',
        'reason':'No feasible A1 orientation: A1 preflight feed: IK failed'})))
    assert not scene.targets and not scene.a1_ranking_pending
    assert scene.state=='next' and not scene.grasp_photo_ready and not sent
    assert [step[0] for step in scene.post_grasp_targets]==['ik_recovery_body_photo']
    node.send_post_grasp_next(scene)
    assert not any(command[0]=='mqtt' for command in sent)
    node.on_control_status(scene,SimpleNamespace(data=json.dumps({
        'state':'completed','task_id':'photo-restored'})))
    assert scene.state==('awaiting_second_target' if second else 'idle')
    assert scene.grasp_photo_ready and scene.workpiece_attachments==attachments
    assert not scene.post_grasp_targets
    assert sent[-1]==('mqtt',('waitingforphoto','no'),{'qos':0,'retain':False})
    assert reports[-1][0]=='ik_recovery_completed'


def test_a1_preflight_still_runs_when_tool_z_rotation_disabled(monkeypatch):
    node,scene,sent,_=make_scene(monkeypatch,'left')
    scene.a1_rank_candidates=True;scene.allow_tool_z_rotation=False;scene.grasp_flow='A1'
    scene.target_index=0;scene.yaw_candidates=None
    q=(0.,0.,0.,1.)
    scene.targets=[('left',(.6,.1,.5),q,(.6,.1,.7)),('left',(.6,.1,.4),q,(.6,.1,.6))]
    scene.a1_rank_publishers={'left':SimpleNamespace(get_subscription_count=lambda:1,
        publish=lambda m:sent.append(('ranked',m)))}
    node.send_next(scene)
    data=json.loads(sent[-1][1].data)
    assert len(data['candidates'])==1 and data['a1_position2_tip']==[.6,.1,.6]


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('occluded', [True, False])
def test_a1_retreat_requests_reverse_of_completed_feed(monkeypatch, side, occluded):
    node, scene, sent, _ = make_scene(monkeypatch, side)
    scene.a1_rank_publishers = {side: SimpleNamespace(get_subscription_count=lambda: 1,
        publish=lambda m: sent.append(json.loads(m.data)))}
    scene.reverse_feed_id = 'completed-feed'
    step = side + ('_occluded_retreat' if occluded else '_retreat')
    scene.post_grasp_targets = [(step, 'cartesian', (.6,.1,.5), (0.,0.,0.,1.))]
    assert node.send_post_grasp_next(scene)
    assert sent[-1]['reverse_feed_id'] == 'completed-feed'
    assert scene.reverse_feed_id is None


@pytest.mark.parametrize('outside', [True, False])
def test_a1_failed_rank_away_from_pre_restores_arm_first(monkeypatch, outside):
    node, scene, sent, _ = make_scene(monkeypatch, 'left')
    scene.a1_ranking_pending = True
    scene.grasp_flow = 'A1'
    scene.saw_motion = False
    scene.target_index = 0
    scene.state = 'waiting'
    scene.outside_elbow_grasp = outside
    scene.targets = [('left', (.6,.1,.5), (0.,0.,0.,1.), (.6,.1,.7))]*2
    scene.position1_goal = None if outside else scene.targets[0][:3]
    node.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state':'rejected','task_id':'failed',
        'reason':'No feasible A1 orientation: A1 preflight feed: IK failed'})))
    assert not sent
    assert [step[0] for step in scene.post_grasp_targets] == [
        'left_ik_recovery_pre', 'ik_recovery_body_photo']
