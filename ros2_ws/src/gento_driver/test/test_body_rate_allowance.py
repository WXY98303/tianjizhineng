"""Torso uses its active allowance while retaining absolute and percentage caps."""
from types import SimpleNamespace
import pytest
from gento_driver.engine import Engine


@pytest.mark.parametrize('configured,active,expected',[(8.,6.,6.),(4.,8.,4.)])
def test_body_uses_full_smaller_percentage(configured,active,expected):
    hw=SimpleNamespace(check_cancel=lambda:None,
        robot=SimpleNamespace(get_sg_dict=lambda:{'body':{'set':{'vel_ratio':active,'acc_ratio':active}}}),
        h=SimpleNamespace(finite=lambda values:None),
        c=SimpleNamespace(body_speed=configured,body_acc=configured,
                          body_cartesian_joint_speed=20.,body_cartesian_joint_acc=25.),
        rated_rate_limits={'body':((100.,)*6,(100.,)*6)})
    caps=Engine.read_body_rate_limits(hw)
    assert caps['speed']==pytest.approx([expected]*6)
    assert caps['acceleration']==pytest.approx([expected]*6)
    # Removing the old 0.9 headroom never permits more than the active rating.
    assert all(v<=active for v in caps['speed']+caps['acceleration'])
    hw.rated_rate_limits={'body':((10000.,)*6,(10000.,)*6)}
    caps=Engine.read_body_rate_limits(hw)
    assert caps['speed']==[20.]*6 and caps['acceleration']==[25.]*6


def test_body_retime_failure_identifies_both_peak_joints(monkeypatch):
    import numpy as np
    from gento_driver import body_cartesian as module
    class Model:
        def __init__(self,limits):pass
        def inverse(self,pose,previous,**kwargs):
            return SimpleNamespace(success=True,joints_deg=[pose[0][3]]+[0.]*5)
    monkeypatch.setattr(module,'LunaBodyKinematics',Model)
    # Keep the eight-round failure deterministic, independently of solver noise.
    proxy=SimpleNamespace(**{name:getattr(np,name) for name in dir(np) if not name.startswith('__')})
    proxy.max=lambda values:1.01
    monkeypatch.setattr(module,'np',proxy)
    start=np.eye(4);start[2,3]=650.;goal=start.copy();goal[0,3]=1.
    snapshot={'body_matrix':start,'body':[0.]*6,'body_limits':[[-180,180]]*6,
              'config':{'body_z_min_m':.4,'body_z_max_m':.76,'body_frame':'body_base',
                        'body_cartesian_speed':.08,'body_cartesian_angular_speed':.2,'timeout':60.}}
    with pytest.raises(ValueError) as caught:
        module.plan_body_line(snapshot,goal,{'speed':[20.]*6,'acceleration':[25.]*6},lambda:None)
    message=str(caught.value)
    assert 'attempts=8' in message and 'speed joint1 point=' in message
    assert 'acceleration joint1 point=' in message
    assert 'limit=20.000000 deg/s' in message and 'limit=25.000000 deg/s^2' in message
