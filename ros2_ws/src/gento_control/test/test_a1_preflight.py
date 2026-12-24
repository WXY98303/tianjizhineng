"""Preflight chains virtual FK endpoints and rejects partial feasible candidates."""
import copy
import threading
import pytest
from gento_control.planning import Planner
from gento_control.a1_ranking import rank_candidates
from test_control import snapshot


def make_planner(arm, reject=None):
    source=snapshot()
    # Simple kinematic test double: joint 1 is flange X in SDK units.
    calls=[]
    def rpc(op, data):
        calls.append((op,copy.deepcopy(data)))
        if op=='ik_endpoint':
            return [data['matrix'][0][3]]+[0.]*6
        if op=='fk':
            matrices=[copy.deepcopy(m) for m in source['matrices']]
            for a in (0,1):matrices[a][0][3]=data['joints'][a][0]
            return matrices
        assert op=='ik'
        if reject is not None:reject(data)
        result=copy.deepcopy(data['starts'])
        result[arm][0]=data['matrices'][arm][0][3]
        return result
    planner=Planner(source,rpc,threading.Event())
    candidates=[]
    for x in (1.,2.):
        p1=copy.deepcopy(source['matrices'][arm]);p1[0][3]=x
        p2=copy.deepcopy(p1);p2[0][3]=x+1.
        candidates.append(dict(yaw_deg=(x-1)*15.,orientation=[0.,0.,0.,1.],
                               matrix=p1,position2_matrix=p2))
    return planner,candidates,calls


@pytest.mark.parametrize('arm',[0,1])
def test_preflight_uses_successive_fk_and_returns_only_approach(arm):
    p,candidates,calls=make_planner(arm)
    original=copy.deepcopy(p.snapshot)
    plans,goal,info=rank_candidates(p,arm,candidates)
    assert p.snapshot==original
    assert plans[arm][0]==[0.]*7
    assert plans[arm][-1][0]==1. and goal==candidates[0]['matrix']
    assert [segment['segment'] for segment in info['a1_choice']['preflight_segments']]==['feed','retreat']
    fk=[d['joints'][arm][0] for op,d in calls if op=='fk']
    assert fk==[1.,2.,2.,3.]
    # No candidate's preflight reference leaks into the next approach.
    assert all(d['reference']==[0.]*7 for op,d in calls if op=='ik_endpoint')


@pytest.mark.parametrize('arm',[0,1])
@pytest.mark.parametrize('stage',['feed','retreat'])
def test_feasible_approach_loses_if_feed_or_retreat_fails(arm,stage):
    def reject(data):
        x=data['matrices'][arm][0][3]
        if 1.<x<2. and (stage=='feed' or data['starts'][arm][0]>x):
            raise ValueError('IK tool-tip Y constraint violated')
    p,candidates,_=make_planner(arm,reject)
    plans,_,info=rank_candidates(p,arm,candidates)
    assert plans[arm][-1][0]==2.
    assert 'A1 preflight '+stage in info['a1_candidates'][0]['rejected']
    assert p.snapshot['joints'][arm]==[0.]*7


@pytest.mark.parametrize('arm',[0,1])
def test_all_downstream_failures_return_no_approach_and_restore_snapshot(arm):
    def reject(data):raise ValueError('joint2 exceeds limits')
    p,candidates,_=make_planner(arm,reject)
    original=p.snapshot
    with pytest.raises(ValueError,match='No feasible A1 orientation'):
        rank_candidates(p,arm,candidates)
    assert p.snapshot is original
