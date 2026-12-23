"""Offline FK and real ROS action protocol on fake hardware; no robot connection."""
import math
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


def test_photo_return_runs_through_driver_checks():
    h = hardware()
    state = dict(session_id='test', joints=[[0.]*7]*2, body=PHOTO2,
                 controller={'body': {'set': dict(vel_ratio=5., acc_ratio=5.)}})
    goal = ExecuteTrajectory.Goal(session_id='test', task_id='home')
    goal.start_state = JointState(name=JOINT_NAMES+BODY_JOINT_NAMES,
                                  position=[0.]*14+list(map(math.radians, PHOTO2)))
    goal.controller_ratios = [5., 5.]
    goal.trajectories = [JointTrajectory(joint_names=BODY_JOINT_NAMES,
                                         points=[JointTrajectoryPoint(positions=[0.]*6)])]
    plans, lines = validate_goal(goal, state, h, 0)
    path = plans[3]
    assert not lines and len(path) > 50 and path[0] == PHOTO2 and path[-1] == [0.]*6
    model = LunaBodyKinematics()
    limits = home_x_limits(model.forward_with_arm_bases(PHOTO2),
                           model.forward_with_arm_bases([0.]*6))
    for point in path:
        progress = point[1] / PHOTO2[1]
        assert 0 <= progress <= 1
        assert point == pytest.approx([q * progress for q in PHOTO2])
        check_home_x(model.forward_with_arm_bases(point), limits, 1e-6, 'test')
    h.body_limits[2] = [-60., 80.]
    with pytest.raises(ValueError, match='joint3 exceeds limits'):
        validate_goal(goal, state, h, 0)


def test_refuse_forward_excursion_and_timeout():
    h = hardware()
    with pytest.raises(ValueError, match='BD_J6 forward excursion'):
        plan_home([0., 45., -100., 0., 0., 0.], h.read_body_rate_limits(), h)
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
    origin = [0., .3, -.7, -.2, 0., 0.]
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
    until(lambda: not g.control.busy)
    assert commands[0] == origin
    if damage:
        assert g.driver.failed and len(commands) == 4
        assert 'forward excursion' in g.driver.last_fault
        assert ('stop', 11) in g.robot.calls
    else:
        assert not g.driver.failed and len(commands) >= 51
        assert commands[-1] == [0.]*6
