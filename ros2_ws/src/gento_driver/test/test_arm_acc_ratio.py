"""Active controller percentage remains a bound even after launch is relaxed."""
from types import SimpleNamespace
import pytest
from gento_driver.engine import Engine


def limits(configured, active):
    def param(name):
        if name.endswith('VelMax'):return 0,180.
        return 0,450. if '.L0.' in name or '.L1.' in name else 900.
    hardware=SimpleNamespace(c=SimpleNamespace(speed=12.,acc=configured,
        cartesian_joint_speed=25.,cartesian_joint_acc=30.),
        robot=SimpleNamespace(get_sg_dict=lambda:{'arms':[
            {'set':{'vel_ratio':12.,'acc_ratio':active}} for _ in range(2)]},
            param_get_float=param),
        h=SimpleNamespace(finite=lambda _:None,check=lambda code,context:None),
        check_cancel=lambda:None,recovery_call=lambda fn,*args:fn(*args))
    return Engine.read_cartesian_rate_limits(hardware,[0,1])


@pytest.mark.parametrize('arm',[0,1])
def test_nine_percent_uses_each_joint_rating_without_fixed_cap(arm):
    old=limits(6.,6.)[arm];new=limits(9.,9.)[arm]
    assert old['acceleration'][1]==pytest.approx(24.3)
    assert new['acceleration'][1]==pytest.approx(36.45)
    assert old['acceleration'][1] < 26.7851 < new['acceleration'][1]
    assert new['acceleration'][2:]==pytest.approx([72.9]*5)
    assert new['headroom']==.9
    assert new['speed']==old['speed']


@pytest.mark.parametrize('configured,active',[(9.,6.),(6.,9.)])
def test_lower_active_or_configured_ratio_still_limits_planning(configured,active):
    assert limits(configured,active)[1]['acceleration'][1]==pytest.approx(24.3)


@pytest.mark.parametrize('acc', [9., 12., 15.])
def test_arm_acc_range(acc):
    from gento_driver.node import validate_motion_ratios
    validate_motion_ratios(SimpleNamespace(speed=100., acc=acc, body_speed=10., body_acc=10.))
    assert limits(acc, 10.)[0]['acceleration'][0] == pytest.approx(450 * min(acc, 10.) * .009)


@pytest.mark.parametrize('name,value', [
    ('acc', 0.), ('acc', -1.), ('acc', 15.01), ('acc', float('nan')),
    ('body_acc', 10.01), ('body_speed', 10.01), ('speed', 100.01),
])
def test_motion_ratio_rejection(name, value):
    from gento_driver.node import validate_motion_ratios
    config = SimpleNamespace(speed=15., acc=12., body_speed=8., body_acc=6.)
    setattr(config, name, value)
    with pytest.raises(ValueError, match=name):
        validate_motion_ratios(config)
