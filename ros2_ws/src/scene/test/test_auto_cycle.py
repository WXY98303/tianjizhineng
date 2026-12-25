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


@pytest.mark.parametrize('active,slot,expected',[(True,3,True),(False,3,False),(True,8,True),(True,9,False)])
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
    scene.body_joint_publisher = Mock()
    scene.dual_joint_publisher = Mock()
    cls.plan_next_place(scene)
    pose = ('dual_home','home') if slot > 8 else ('dual_carry','grasp_success_cat_move_Arms_posture')
    assert scene.place_actions == [('body_joints','body_home'), pose]
    start.assert_not_called()
    for step in ('body_joints', pose[0]):
        assert scene.state == 'waiting' and scene.place_step[0] == step
        start.assert_not_called()
        cls.on_control_status(scene, SimpleNamespace(data=json.dumps(dict(state='completed', task_id=step))))
        cls.send_place_next(scene)
    scene.dual_joint_publisher.publish.assert_called_once()
    assert scene.dual_joint_publisher.publish.call_args.args[0].position == [0. if slot > 8 else 1.]*14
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
        # Once the placement and final home finish, the same flow requests S6.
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
