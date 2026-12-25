"""Automatic navigation/grasp/place transitions, with no robot commands."""
import json
import threading
from types import SimpleNamespace
from unittest.mock import Mock
import pytest
from test_dry_run import import_scene_node, FakeCarNavigation


def test_place_arrival_starts_place_without_manual_request_once(monkeypatch):
    cls=import_scene_node(monkeypatch)
    start=Mock()
    def place(obj):
        start()
        obj.state='parking_wait'
        obj.place_actions=[('parking','left')]
    monkeypatch.setattr(cls,'start_place',place)
    nav=FakeCarNavigation()
    nav.start('S1')
    scene=SimpleNamespace(state='car_wait',auto_cycle_active=True,car_place_requested=False,
                          car_grasp_entry_pending=False,car_navigation=nav,report=Mock())
    cls.poll_car_navigation(scene)
    start.assert_not_called()
    nav.allow_arrival=True
    cls.poll_car_navigation(scene)
    start.assert_called_once()
    cls.poll_car_navigation(scene)
    start.assert_called_once()
    assert scene.state=='next'


@pytest.mark.parametrize('active,slot,expected',[(True,3,True),(False,3,False),(True,8,True),(True,9,False),(False,9,False)])
def test_place_final_pose_completion_returns_to_s6_only_when_enabled(monkeypatch,active,slot,expected):
    cls=import_scene_node(monkeypatch)
    start=Mock()
    monkeypatch.setattr(cls,'handle_start',start)
    scene=SimpleNamespace(workpiece_faces={'left':None,'right':None}, place_step=None,
                          place_active=True,state='next',auto_cycle_active=active,
                          place_slot=slot,report=Mock())
    scene.arm_positions = {('body_home','body_joints'): [0.]*6,
                           ('home','left'): [0.]*7, ('home','right'): [0.]*7}
    for side in ('left','right'):
        scene.arm_positions['grasp_success_cat_move_Arms_posture', side] = [1.]*7
    scene.last_task_id = None
    scene.get_clock = Mock()
    scene.placement_home_publisher = Mock()
    scene.dual_joint_publisher = Mock()
    scene.car_navigation = FakeCarNavigation()
    cls.plan_next_place(scene)
    pose = ('dual_carry','grasp_success_cat_move_Arms_posture')
    assert scene.place_actions == [('body_joints','body_home'), pose]
    start.assert_not_called()
    for step in ('body_joints', pose[0]):
        assert scene.state == 'waiting' and scene.place_step[0] == step
        start.assert_not_called()
        cls.on_control_status(scene, SimpleNamespace(data=json.dumps(dict(state='completed', task_id=step))))
        cls.send_place_next(scene)
    scene.dual_joint_publisher.publish.assert_called_once()
    assert scene.dual_joint_publisher.publish.call_args.args[0].position == [1.]*14
    if slot > 8:
        assert scene.state == 'car_wait' and scene.car_navigation.station == 'S6'
        assert not scene.auto_cycle_active and not scene.grasp_photo_ready
        scene.car_navigation.allow_arrival = True
        cls.poll_car_navigation(scene)
        assert not scene.capacity_return_pending
        assert scene.place_slot == 9
    assert scene.state=='idle' and not scene.place_active
    if expected:
        assert start.call_args.args[1].data=='start'
    else:
        start.assert_not_called()
    if slot>8:assert not scene.auto_cycle_active


@pytest.mark.parametrize('held',[False,True])
@pytest.mark.parametrize('active',[False,True])
def test_all_no_held_returns_for_confirmation_empty_ends(monkeypatch,held,active):
    cls=import_scene_node(monkeypatch)
    end=Mock()
    monkeypatch.setattr(cls,'handle_start',end)
    scene=SimpleNamespace(state='awaiting_second_target' if held else 'idle',
        queue_lock=threading.Lock(),queue=json.dumps(dict.fromkeys(
            ('label','position1','position2','orientation'),'no')).encode(),
        auto_cycle_active=active,grasp_photo_ready=True,restore_mode=False,preset_name=None,
        dry_run=False,control_state='completed',attached_workpiece=('left',0.) if held else None,
        workpiece_faces={'left':'front' if held else None,'right':None},report=Mock(),
        arm_positions={('body_home','body_joints'):[0.]*6,('grasp_success_cat_move_Arms_posture','left'):[0.]*7,('grasp_success_cat_move_Arms_posture','right'):[0.]*7})
    cls.tick(scene)
    assert scene.auto_cycle_active is held and not scene.grasp_photo_ready
    if held:
        assert scene.state=='next' and scene.post_grasp_targets
        end.assert_not_called()
        # Once the placement and carry pose finish, the same flow requests S6.
        scene.place_actions=[]
        scene.place_mode='final'
        scene.place_slot=2
        cls.send_place_next(scene)
        assert end.call_args.args[1].data=='start'
        # At the next empty-handed photo, all-no ends instead of returning again.
        scene.state='idle'
        scene.queue=json.dumps(dict.fromkeys(
            ('label','position1','position2','orientation'),'no')).encode()
        scene.grasp_photo_ready=True
        scene.attached_workpiece=None
        scene.workpiece_faces={'left':None,'right':None}
        cls.tick(scene)
        assert not scene.auto_cycle_active
        assert end.call_args.args[1].data=='end'
    else:
        assert end.call_args.args[1].data=='end'


def test_auto_s6_arrival_preserves_ready_check(monkeypatch):
    cls=import_scene_node(monkeypatch)
    nav=FakeCarNavigation()
    nav.start('S6')
    nav.allow_arrival=True
    nav.client=SimpleNamespace(call=Mock())
    nav.executor=SimpleNamespace(submit=Mock(return_value=Mock()))
    scene=SimpleNamespace(state='car_wait',car_grasp_entry_pending=True,
        auto_cycle_active=True,car_navigation=nav,report=Mock(),start_sequence_stage=None,
        preset_name=None,queue=None,dry_run=False,restore_mode=False,control_state='completed',
        attached_workpiece=None,workpiece_faces={'left':None,'right':None},grasp_require_s6_ready=True,
        send_parallel_grippers=Mock())
    cls.poll_car_navigation(scene)
    assert scene.state=='grasp_station_check'
    nav.executor.submit.assert_called_once_with(nav.client.call,'/ready',None)
    scene.send_parallel_grippers.assert_not_called()


@pytest.mark.parametrize('limit', [0, 2, 5, 8])
def test_second_target_limit_goes_to_place_before_filtering(monkeypatch, limit):
    from test_a2 import make_scene, payload
    cls, scene, sent, reports = make_scene(monkeypatch, 'right', second=True)
    scene.workpiece_range = dict(x_min=.7, x_max=.94, y_min=-.25, y_max=.25)
    from scene.node import read_second_vision_limit
    scene.second_vision_limit = read_second_vision_limit({} if limit == 5 else {'second_vision_limit': limit})
    for i in range(1, limit + 2):
        scene.queue = payload('right', tilt=10.)
        cls.tick(scene)
        assert scene.second_vision_count == i
        if i <= limit:
            assert scene.state == 'awaiting_second_target' and scene.grasp_photo_ready
    assert scene.state == 'next' and not scene.grasp_photo_ready
    assert len([m for m in sent if m[0] == 'mqtt']) == limit
    assert reports[-2] == ('single_workpiece_place', dict(reason='vision_limit', received=limit+1))
    assert scene.post_grasp_targets[-1][0].endswith('_empty_carry')


def test_only_last_slot_skips_second_photo(monkeypatch):
    from test_a2 import make_scene
    cls, scene, sent, reports = make_scene(monkeypatch, 'right', second=True)
    scene.place_slot = 8
    assert cls.request_grasp_photo(scene)
    assert scene.state == 'next' and not scene.grasp_photo_ready and not sent
    assert reports[-2][1]['reason'] == 'last_slot'


@pytest.mark.parametrize('command', ['start', 'grasp'])
def test_explicit_new_batch_after_full_return(monkeypatch, command):
    cls = import_scene_node(monkeypatch)
    scene = SimpleNamespace(state='idle', place_slot=9, second_vision_count=6,
        start_sequence_stage=None, preset_name=None, report=Mock(), car_navigation=FakeCarNavigation(),
        grasp_require_s6_ready=False, gripper_publishers={'left': Mock(), 'right': Mock()},
        send_parallel_grippers=Mock())
    cls.handle_start(scene, SimpleNamespace(data=command))
    if command == 'start':
        assert scene.place_slot == 9
        scene.car_navigation.allow_arrival = True
        cls.poll_car_navigation(scene)
    assert scene.place_slot == 1 and scene.second_vision_count == 0
    scene.send_parallel_grippers.assert_called_once_with('start')


def test_replayed_handover_target_does_not_count_twice(monkeypatch):
    from test_a2 import make_scene, payload
    cls, scene, sent, reports = make_scene(monkeypatch, 'right', second=True)
    scene.second_vision_count = 5
    scene.replaying_second_target = True
    scene.workpiece_range = dict(x_min=.7, x_max=.94, y_min=-.25, y_max=.25)
    scene.queue = payload('right', tilt=10.)
    cls.tick(scene)
    assert scene.second_vision_count == 5 and not scene.replaying_second_target
    assert not any(event == 'single_workpiece_place' for event, _ in reports)


@pytest.mark.parametrize('value', [-1, True, 2.5, '5', None])
def test_invalid_second_vision_limit(monkeypatch, value):
    import_scene_node(monkeypatch)
    from scene.node import read_second_vision_limit
    with pytest.raises(ValueError, match='second_vision_limit'):
        read_second_vision_limit({'second_vision_limit': value})


@pytest.mark.parametrize('mode', ['align_first', 'align_remaining', 'handover', 'final'])
def test_only_place_steps_use_synchronized_home(monkeypatch, mode):
    cls = import_scene_node(monkeypatch)
    scene = SimpleNamespace(place_mode=mode, place_actions=[('body_joints', 'body_home')],
                            body_joint_publisher=Mock(), placement_home_publisher=Mock(),
                            arm_positions={('body_home', 'body_joints'): [0.]*6},
                            get_clock=Mock(), report=Mock())
    cls.send_place_next(scene)
    assert scene.body_joint_publisher.publish.call_count == int(mode == 'align_first')
    assert scene.placement_home_publisher.publish.call_count == int(mode != 'align_first')
