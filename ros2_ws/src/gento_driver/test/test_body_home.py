"""Offline FK and real ROS action protocol on fake hardware; no robot connection."""
import math
from types import SimpleNamespace as NS

import pytest
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from gento_interfaces.action import ExecuteTrajectory
from gento_driver.body_home import check_home_fk, plan_home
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


FIELD_START = [0., 20.802, -52.26, -25.115, 0., 0.]


@pytest.mark.parametrize('origin', [FIELD_START, PHOTO2, [0., 6.22, -43.68, -4.78, 0., -28.65]])
def test_staged_return_runs_through_driver_checks(origin):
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
    assert [stop[0] for stop in path.stops.values()] == ['J4', 'J3']
    start = 0
    expected = origin.copy()
    for end, joint in zip(path.stops, (3, 2)):
        expected[joint] = origin[joint] / 2
        assert path[end-1] == pytest.approx(expected)
        for q in path[start:end]:
            assert all(q[k] == expected[k] for k in range(6) if k != joint)
        start = end
    for point in path[start:]:
        assert point == pytest.approx([v * point[1] / origin[1] for v in expected])
    if origin == FIELD_START:
        stages = [model.forward_with_arm_bases(path[end-1]) for end in path.stops]
        assert stages[0][0][0][3] == pytest.approx(50.0201, abs=.001)
        assert stages[1][0][0][3] == pytest.approx(-78.6847, abs=.001)
        assert stages[1][1][0][0][3] == pytest.approx(41.5511, abs=.001)
    h.body_limits[2] = [-40., 80.]
    with pytest.raises(ValueError, match='joint3 exceeds limits'):
        validate_goal(goal, state, h, 0)


def test_refuse_timeout():
    h = hardware()
    h.c.timeout = 2.
    with pytest.raises(ValueError, match='timeout'):
        plan_home(PHOTO2, h.read_body_rate_limits(), h)


def test_home_still_rejects_nonfinite_feedback():
    body, bases = LunaBodyKinematics().forward_with_arm_bases(PHOTO2)
    bases[1][0][3] = float('nan')
    with pytest.raises(ValueError, match='Nonfinite'):
        check_home_fk(body, bases)


def test_stop_before_first_home_point():
    h = hardware()

    def cancel():
        raise ValueError('Motion cancelled by stop request')

    h.check_cancel = cancel
    with pytest.raises(ValueError, match='cancelled'):
        plan_home(PHOTO2, h.read_body_rate_limits(), h)


@pytest.mark.parametrize('sign', [-1., 1.])
def test_home_stream_crosses_endpoint_x_and_reaches_halfway(graph, sign):
    g = graph
    origin = [0., sign*.5, -sign*.7, -sign*.2, 0., 0.]
    with g.driver.sdk_lock:
        g.robot.body_positions = origin[:]
    commands = []
    send = g.robot.runtime_set_joint_pos_cmd

    def record(obj, point):
        result = send(obj, point)
        if obj == 3:
            commands.append(point[:])
        return result

    g.robot.runtime_set_joint_pos_cmd = record
    pub = g.client.create_publisher(JointState, '/gento_control/body/target_joints', 1)
    until(lambda: pub.get_subscription_count() > 0)
    msg = JointState(name=BODY_JOINT_NAMES, position=[0.]*6)
    msg.header.stamp = g.client.get_clock().now().to_msg()
    pub.publish(msg)
    until(lambda: len(commands) >= 51)
    assert commands[50][3] == pytest.approx(origin[3] / 2)
    until(lambda: not g.control.busy, timeout=15.)
    assert commands[0] == origin
    assert not g.driver.failed and len(commands) >= 151
    first_j2 = next(k for k, q in enumerate(commands) if q[1] != origin[1])
    assert commands[first_j2-1][2:4] == pytest.approx([origin[2]/2, origin[3]/2])
    assert commands[-1] == [0.]*6
    model = LunaBodyKinematics()
    x = [model.forward(q)[0][3] for q in commands]
    assert min(x) < min(x[0], x[-1]) or max(x) > max(x[0], x[-1])


@pytest.mark.parametrize('joint', ['J4', 'J3'])
def test_resume_on_first_in_tolerance_feedback(monkeypatch, joint):
    from gento_driver.node import Bridge
    from gento_driver import node
    expected = [0., 6., -14., -2., 0., 0.]
    model = LunaBodyKinematics()
    target = model.forward(expected)
    active = dict(body_next_index=1, plans={3: [expected, [0.]*6]},
                  home_stops={1: (joint, target)}, started=5.)
    driver = NS(c=NS(tolerance=.2, body_position_tolerance_mm=1., body_orientation_tolerance_deg=.2),
                get_logger=lambda: NS(info=lambda _: None))
    monkeypatch.setattr(node, 'time', NS(monotonic=lambda: 10.))
    off = expected.copy()
    off[2] += 1.
    for joints, matrix in [(off, target), (expected, model.forward(off))]:
        Bridge.check_home_stage(driver, active, dict(body=joints, body_matrix=matrix))
        assert 1 in active['home_stops'] and 'body_stream_start' not in active
    Bridge.check_home_stage(driver, active, dict(body=expected, body_matrix=target))
    assert not active['home_stops']
    assert active['started'] == 5. and active['body_stream_start'] == 10.


def test_already_zero_axes_have_no_intermediate_commands():
    h = hardware()
    path = plan_home([0., 0., 0., 0., 0., 0.], h.read_body_rate_limits(), h)
    assert not path.stops and all(point == [0.]*6 for point in path)


def test_placement_home_synchronized_stream(graph):
    g = graph
    origin = [.1, .5, -.7, -.2, .1, -.3]
    with g.driver.sdk_lock:
        g.robot.body_positions = origin[:]
    commands = []
    send = g.robot.runtime_set_joint_pos_cmd

    def record(obj, point):
        if obj == 3:
            commands.append(point[:])
        return send(obj, point)

    g.robot.runtime_set_joint_pos_cmd = record
    pub = g.client.create_publisher(JointState, '/gento_control/body/placement_home', 1)
    until(lambda: pub.get_subscription_count() > 0)
    msg = JointState(name=BODY_JOINT_NAMES, position=[0.]*6)
    msg.header.stamp = g.client.get_clock().now().to_msg()
    pub.publish(msg)
    until(lambda: len(commands) > 1)
    until(lambda: not g.control.busy, timeout=10.)
    assert not g.driver.failed
    assert commands[0] == origin and commands[-1] == [0.]*6
    for point in commands:
        assert point == pytest.approx([q * point[1] / origin[1] for q in origin])


def test_placement_home_checks_limits_and_rejects_nonzero():
    h = hardware()
    state = dict(session_id='test', joints=[[0.]*7]*2, body=PHOTO2,
                 controller={'body': {'set': dict(vel_ratio=5., acc_ratio=5.)}})
    goal = ExecuteTrajectory.Goal(session_id='test', task_id='home', placement_home=True)
    goal.start_state = JointState(name=JOINT_NAMES+BODY_JOINT_NAMES,
                                  position=[0.]*14+list(map(math.radians, PHOTO2)))
    goal.controller_ratios = [5., 5.]
    goal.trajectories = [JointTrajectory(joint_names=BODY_JOINT_NAMES,
                                         points=[JointTrajectoryPoint(positions=[0.]*6)])]
    path = validate_goal(goal, state, h, 0)[0][3]
    assert not path.stops and path[-1] == [0.]*6
    h.body_limits[2] = [-40., 80.]
    with pytest.raises(ValueError, match='joint3 exceeds limits'):
        validate_goal(goal, state, h, 0)
    goal.trajectories[0].points[0].positions[0] = .1
    with pytest.raises(ValueError, match='single all-zero'):
        validate_goal(goal, state, h, 0)
