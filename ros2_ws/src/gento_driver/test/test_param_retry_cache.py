"""Tests for session caching of static VelMax/AccMax ratings and SDK=-12 retries."""
from types import SimpleNamespace
import pytest

from gento_driver import engine as engine_mod
from gento_driver import sdk_ops
from gento_driver.engine import Engine
from gento_driver.node import Bridge
from gento_control.elbow import chain, identity


def make_engine(monkeypatch, param_fn=None, link_state=lambda: 1):
    monkeypatch.setattr(engine_mod, 'PARAM_GET_RETRY_DELAY_S', 0.)
    monkeypatch.setattr(sdk_ops, 'PARAM_GET_RETRY_DELAY_S', 0.)
    ratios = {
        'arms': [{'set': {'vel_ratio': 10., 'acc_ratio': 6.}} for _ in range(2)],
        'body': {'set': {'vel_ratio': 8., 'acc_ratio': 6.}},
        'head': {'set': {'vel_ratio': 5., 'acc_ratio': 6.}},
    }
    reads = []

    def default_param(name):
        reads.append(name)
        if name.endswith('VelMax'):
            return 0, 180.
        if name.endswith('AccMax'):
            return 0, 400.
        return 0, -180. if name.endswith('Neg') else 180.

    def wrapped_param(name):
        if param_fn is not None:
            return param_fn(name, reads)
        return default_param(name)

    robot = SimpleNamespace(
        get_sg_dict=lambda: ratios,
        param_get_float=wrapped_param,
        check_link_state=link_state,
        unlink=lambda: None,
        cleanup=lambda: None,
    )
    config = SimpleNamespace(
        enable_control=True,
        enable_head_control=True,
        speed=12.,
        acc=9.,
        body_speed=10.,
        body_acc=6.,
        cartesian_joint_speed=50.,
        cartesian_joint_acc=50.,
        body_cartesian_joint_speed=50.,
        body_cartesian_joint_acc=50.,
    )
    hw = Engine(robot, sdk_ops, 0, config)
    hw.head_dof = 2
    return hw, ratios, reads


def test_arm_rate_limits_cache_static_ratings_and_refresh_ratios(monkeypatch):
    hw, ratios, reads = make_engine(monkeypatch)
    first = hw.read_cartesian_rate_limits([0, 1])
    assert len(reads) == 28
    assert first[0]['speed'][3] == pytest.approx(180. * 0.10 * 0.9)
    assert first[0]['acceleration'][3] == pytest.approx(400. * 0.06 * 0.9)

    ratios['arms'][0]['set'] = {'vel_ratio': 5., 'acc_ratio': 9.}
    second = hw.read_cartesian_rate_limits([0, 1])
    assert len(reads) == 28
    assert second[0]['vel_ratio'] == 5.
    assert second[0]['acc_ratio'] == 9.
    assert second[0]['speed'][3] == pytest.approx(180. * 0.05 * 0.9)
    assert second[0]['acceleration'][3] == pytest.approx(400. * 0.09 * 0.9)

    hw.close()
    assert hw.rated_rate_limits == {}


def test_body_and_head_rate_limits_cache_ratings_and_refresh_ratios(monkeypatch):
    hw, ratios, reads = make_engine(monkeypatch)
    body1 = hw.read_body_rate_limits()
    assert len(reads) == 12
    assert body1['speed'][0] == pytest.approx(180. * 0.08 * 0.9)

    ratios['body']['set'] = {'vel_ratio': 4., 'acc_ratio': 3.}
    body2 = hw.read_body_rate_limits()
    assert len(reads) == 12
    assert body2['speed'][0] == pytest.approx(180. * 0.04 * 0.9)
    assert body2['acceleration'][0] == pytest.approx(400. * 0.03 * 0.9)

    head1 = hw.read_head_rate_limits()
    assert len(reads) == 16
    assert head1['speed'][0] == pytest.approx(180. * 0.05 * 0.9)

    ratios['head']['set'] = {'vel_ratio': 10., 'acc_ratio': 8.}
    head2 = hw.read_head_rate_limits()
    assert len(reads) == 16
    assert head2['speed'][0] == pytest.approx(180. * 0.10 * 0.9)
    assert head2['acceleration'][0] == pytest.approx(400. * 0.08 * 0.9)


def test_transient_sdk_minus_12_retries_and_succeeds(monkeypatch):
    failures = {'R.A0.L3.BASIC.VelMax': 2, 'R.B.L2.BASIC.AccMax': 1}

    def flaky(name, reads):
        reads.append(name)
        if failures.get(name, 0) > 0:
            failures[name] -= 1
            return -12, 0.
        return 0, 180. if name.endswith('VelMax') else 400.

    hw, _, reads = make_engine(monkeypatch, param_fn=flaky)
    arm_caps = hw.read_cartesian_rate_limits([0])
    assert arm_caps[0]['rated_speed_deg_s'][3] == 180.
    assert reads.count('R.A0.L3.BASIC.VelMax') == 3
    assert ('arm', 0) in hw.rated_rate_limits

    # Subsequent call uses cached values without touching SDK parameters.
    before = len(reads)
    hw.read_cartesian_rate_limits([0])
    assert len(reads) == before

    body_caps = hw.read_body_rate_limits()
    assert body_caps['acceleration'][2] == pytest.approx(400. * 0.06 * 0.9)
    assert reads.count('R.B.L2.BASIC.AccMax') == 2


def test_persistent_sdk_minus_12_fails_and_does_not_cache_partial(monkeypatch):
    def always_fail_l3(name, reads):
        reads.append(name)
        if name == 'R.A0.L3.BASIC.VelMax':
            return -12, 0.
        return 0, 180. if name.endswith('VelMax') else 400.

    hw, _, reads = make_engine(monkeypatch, param_fn=always_fail_l3)
    with pytest.raises(RuntimeError, match='arm0 joint4 VelMax failed: SDK=-12'):
        hw.read_cartesian_rate_limits([0])
    assert reads.count('R.A0.L3.BASIC.VelMax') == 3
    assert ('arm', 0) not in hw.rated_rate_limits


@pytest.mark.parametrize('code', [-1, -27])
def test_non_minus_12_error_does_not_retry(monkeypatch, code):
    def fail_once(name, reads):
        reads.append(name)
        if name == 'R.A0.L3.BASIC.VelMax':
            return code, 0.
        return 0, 180. if name.endswith('VelMax') else 400.

    hw, _, reads = make_engine(monkeypatch, param_fn=fail_once)
    with pytest.raises(RuntimeError, match=f'arm0 joint4 VelMax failed: SDK={code}'):
        hw.read_cartesian_rate_limits([0])
    assert reads.count('R.A0.L3.BASIC.VelMax') == 1


def test_sdk_minus_12_stops_retrying_when_link_lost_or_cancelled(monkeypatch):
    link = [1]

    def drop_link(name, reads):
        reads.append(name)
        if name == 'R.A0.L0.BASIC.VelMax':
            link[0] = 0
            return -12, 0.
        return 0, 180.

    hw, _, reads = make_engine(monkeypatch, param_fn=drop_link, link_state=lambda: link[0])
    with pytest.raises(RuntimeError, match='arm0 joint1 VelMax failed: SDK=-12'):
        hw.read_cartesian_rate_limits([0])
    assert reads.count('R.A0.L0.BASIC.VelMax') == 1

    hw2, _, reads2 = make_engine(monkeypatch, param_fn=lambda name, r: (r.append(name), hw2.cancel_requested.set(), (-12, 0.))[2])
    with pytest.raises(ValueError, match='Motion cancelled'):
        hw2.read_cartesian_rate_limits([0])
    assert len(reads2) == 1


def test_read_limits_and_elbow_model_retry_transient_sdk_minus_12(monkeypatch):
    monkeypatch.setattr(sdk_ops, 'PARAM_GET_RETRY_DELAY_S', 0.)
    limit_fails = {'R.A0.L4.BASIC.LimitPos': 2}
    limit_reads = []

    def get_limit(name):
        limit_reads.append(name)
        if limit_fails.get(name, 0) > 0:
            limit_fails[name] -= 1
            return -12, 0.
        return 0, -180. if name.endswith('Neg') else 180.

    robot = SimpleNamespace(param_get_float=get_limit, check_link_state=lambda: 1)
    limits = sdk_ops.read_limits(robot, 0)
    assert len(limits) == 7
    assert limit_reads.count('R.A0.L4.BASIC.LimitPos') == 3

    q = [30., 45., -20., -90., 0., 10., 0.]
    dimensions = [158.6, 264., 264., 18., 87.]
    matrix = chain(q, dimensions)[0]
    names = {'L0.DH.D': 158.6, 'L2.DH.D': 264., 'L4.DH.D': 264., 'L3.DH.A': 18., 'FLANGE.D': 87.}
    elbow_fails = {'type': 1, 'R.A0.L4.DH.D': 2}
    elbow_reads = []

    def get_type(name):
        elbow_reads.append(name)
        if elbow_fails['type'] > 0:
            elbow_fails['type'] -= 1
            return -12, 0
        return 0, 1017

    def get_dim(name):
        elbow_reads.append(name)
        if elbow_fails.get(name, 0) > 0:
            elbow_fails[name] -= 1
            return -12, 0.
        return 0, names[name.split('.', 2)[2]]

    node = SimpleNamespace(
        engine=SimpleNamespace(
            robot=SimpleNamespace(param_get_int=get_type, param_get_float=get_dim, check_link_state=lambda: 1),
            h=sdk_ops,
            check_cancel=lambda: None,
            sample=lambda: ([q, q], [matrix, matrix]),
            sample_body=lambda: [0.] * 6,
        ),
        session='s1',
        c=SimpleNamespace(sdk_length_to_m=.001),
        body_geometry=SimpleNamespace(arm_bases_in_body=lambda _: [identity(), identity()]),
    )
    model = Bridge.elbow_model(node, 0)
    assert model['dimensions'] == dimensions
    assert elbow_reads.count('R.A0.BASIC.Type') == 2
    assert elbow_reads.count('R.A0.L4.DH.D') == 3
