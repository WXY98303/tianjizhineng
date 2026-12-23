"""Offline FK and real ROS action protocol on fake hardware; no robot connection."""
import math
import time
from types import SimpleNamespace as NS

import pytest
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from gento_interfaces.action import ExecuteTrajectory
from gento_driver.body_home import check_home_x, frame_x, home_x_limits, plan_home
from gento_driver.body_kinematics import LunaBodyKinematics
from gento_driver.conversions import JOINT_NAMES, BODY_JOINT_NAMES
from gento_driver.safety import validate_goal
from test_architecture import graph, until


PHOTO2 = [0., 29.55, -70.85, -15.27, 0., -28.65]


def hardware():
    return NS(c=NS(timeout=60., command_max_age=1., body_cartesian_speed=.08,
                   body_cartesian_angular_speed=.2),
              robot=NS(max_point=5000), check_cancel=lambda: None,
              body_limits=[[-180., 180.]]*6, read_cartesian_rate_limits=lambda moving: {},
              read_body_rate_limits=lambda: dict(speed=[20.]*6, acceleration=[25.]*6))


def test_staged_return_runs_through_driver_checks():
    origin = [0., 6.22, -43.68, -4.78, 0., -28.65]
    h = hardware()
    state = dict(session_id='test', joints=[[0.]*7]*2, body=origin,
                 controller={'body': {'set': dict(vel_ratio=5., acc_ratio=5.)}})
    goal = ExecuteTrajectory.Goal(session_id='test', task_id='home')
    goal.start_state = JointState(name=JOINT_NAMES+BODY_JOINT_NAMES,
                                  position=[0.]*14+list(map(math.radians, origin)))
    goal.controller_ratios = [5., 5.]
    goal.trajectories = [JointTrajectory(joint_names=BODY_JOINT_NAMES,
                                         points=[JointTrajectoryPoint(positions=[0.]*6)])]
    plans, lines = validate_goal(goal, state, h, 0)
    path = plans[3]
    assert not lines and len(path) > 50 and path[0] == origin and path[-1] == [0.]*6
    model = LunaBodyKinematics()
    limits = home_x_limits(model.forward_with_arm_bases(origin),
                           model.forward_with_arm_bases([0.]*6))
    assert [stop[0] for stop in path.stops.values()] == ['J4', 'J3', 'J4', 'J3']
    start = 0
    expected = origin.copy()
    for end, joint, fraction in zip(path.stops, (3, 2, 3, 2), (2/3, 2/3, 1/3, 1/3)):
        expected[joint] = origin[joint] * fraction
        assert path[end-1] == pytest.approx(expected)
        for q in path[start:end]:
            assert all(q[k] == expected[k] for k in range(6) if k != joint)
        start = end
    for point in path[start:]:
        assert point == pytest.approx([v * point[1] / origin[1] for v in expected])
    for point in path:
        check_home_x(model.forward_with_arm_bases(point), limits, 1e-6, 'test')
    h.body_limits[2] = [-40., 80.]
    with pytest.raises(ValueError, match='joint3 exceeds limits'):
        validate_goal(goal, state, h, 0)


def test_refuse_photo2_before_motion_and_timeout():
    h = hardware()
    with pytest.raises(ValueError, match='BD_J6 backward excursion at stage 2'):
        plan_home(PHOTO2, h.read_body_rate_limits(), h)
    h.c.timeout = 2.
    with pytest.raises(ValueError, match='timeout'):
        plan_home(PHOTO2, h.read_body_rate_limits(), h)


def test_arm_base_forward_excursion_while_tip_stays_fixed():
    model = LunaBodyKinematics()
    zero = model.forward_with_arm_bases([0.]*6)
    tilted = model.forward_with_arm_bases([0., 0., 0., -2., 0., 0.])
    assert frame_x(*zero)[0] == pytest.approx(frame_x(*tilted)[0])
    with pytest.raises(ValueError, match='left_base forward excursion'):
        check_home_x(tilted, home_x_limits(zero, zero), 1., 'feedback')


def test_photo2_moving_j3_one_third_first_exceeds_rear_boundary():
    model = LunaBodyKinematics()
    limits = home_x_limits(model.forward_with_arm_bases(PHOTO2),
                           model.forward_with_arm_bases([0.]*6))
    partial = PHOTO2.copy()
    partial[2] *= 2/3
    with pytest.raises(ValueError, match='BD_J6 backward excursion'):
        check_home_x(model.forward_with_arm_bases(partial), limits, 1., 'feedback')


def test_stop_before_first_home_point():
    h = hardware()

    def cancel():
        raise ValueError('Motion cancelled by stop request')

    h.check_cancel = cancel
    with pytest.raises(ValueError, match='cancelled'):
        plan_home(PHOTO2, h.read_body_rate_limits(), h)


@pytest.mark.parametrize('damage', [False, True])
def test_home_stream_and_feedback_stop(graph, damage):
    g = graph
    origin = [0., .1, -.7, -.2, 0., 0.]
    with g.driver.sdk_lock:
        g.robot.body_positions = origin[:]
    commands = []
    send = g.robot.runtime_set_joint_pos_cmd

    def record(obj, point):
        result = send(obj, point)
        if obj == 3:
            commands.append(point[:])
            if damage and len(commands) == 4:
                g.robot.body_positions[1] -= 1.
        return result

    g.robot.runtime_set_joint_pos_cmd = record
    pub = g.client.create_publisher(JointState, '/gento_control/body/target_joints', 1)
    until(lambda: pub.get_subscription_count() > 0)
    msg = JointState(name=BODY_JOINT_NAMES, position=[0.]*6)
    msg.header.stamp = g.client.get_clock().now().to_msg()
    pub.publish(msg)
    until(lambda: len(commands) >= 4)
    if not damage:
        until(lambda: len(commands) >= 51)
        time.sleep(.25)
        assert len(commands) == 51
        assert commands[-1][3] == pytest.approx(origin[3] * 2/3)
    until(lambda: not g.control.busy, timeout=15.)
    assert commands[0] == origin
    if damage:
        assert g.driver.failed and len(commands) == 4
        assert 'forward excursion' in g.driver.last_fault
        assert ('stop', 11) in g.robot.calls
    else:
        assert not g.driver.failed and len(commands) >= 251
        first_j2 = next(k for k, q in enumerate(commands) if q[1] != origin[1])
        assert commands[first_j2-1][2:4] == pytest.approx([origin[2]/3, origin[3]/3])
        assert commands[-1] == [0.]*6


def test_final_stage_requires_continuous_feedback_before_j2(monkeypatch):
    from gento_driver.node import Bridge
    from gento_driver import node
    expected = [0., 6., -14., -2., 0., 0.]
    model = LunaBodyKinematics()
    target = model.forward(expected)
    active = dict(body_next_index=1, plans={3: [expected, [0.]*6]},
                  home_stops={1: ('J3', target)}, started=5.)
    driver = NS(c=NS(tolerance=.2, body_position_tolerance_mm=1., body_orientation_tolerance_deg=.2),
                get_logger=lambda: NS(info=lambda _: None))
    clock = NS(monotonic=lambda: now)
    monkeypatch.setattr(node, 'time', clock)
    for now, offset in [(10., 0.), (10.4, 1.), (11., 0.), (11.4, 0.), (11.6, 0.)]:
        q = expected.copy()
        q[2] += offset
        Bridge.check_home_stage(driver, active, dict(body=q, body_matrix=model.forward(q)))
        assert (1 in active['home_stops']) == (now < 11.6)
    assert active['started'] == 5. and active['body_stream_start'] == 11.6


def test_already_zero_axes_have_no_intermediate_commands():
    h = hardware()
    path = plan_home([0., 0., 0., 0., 0., 0.], h.read_body_rate_limits(), h)
    assert not path.stops and all(point == [0.]*6 for point in path)
