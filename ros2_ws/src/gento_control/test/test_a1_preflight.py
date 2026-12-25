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
    assert [segment['segment'] for segment in info['a1_choice']['preflight_segments']]==['feed']
    fk=[d['joints'][arm][0] for op,d in calls if op=='fk']
    assert fk==[1.,2.]
    # No candidate's preflight reference leaks into the next approach.
    assert all(d['reference']==[0.]*7 for op,d in calls if op=='ik_endpoint')


@pytest.mark.parametrize('arm',[0,1])
def test_feasible_approach_loses_if_feed_fails(arm):
    def reject(data):
        x=data['matrices'][arm][0][3]
        if 1.<x<2.:
            raise ValueError('IK tool-tip Y constraint violated')
    p,candidates,_=make_planner(arm,reject)
    plans,_,info=rank_candidates(p,arm,candidates)
    assert plans[arm][-1][0]==2.
    assert 'A1 preflight feed' in info['a1_candidates'][0]['rejected']
    assert p.snapshot['joints'][arm]==[0.]*7


@pytest.mark.parametrize('arm',[0,1])
def test_all_downstream_failures_return_no_approach_and_restore_snapshot(arm):
    def reject(data):raise ValueError('joint2 exceeds limits')
    p,candidates,_=make_planner(arm,reject)
    original=p.snapshot
    with pytest.raises(ValueError,match='No feasible A1 orientation'):
        rank_candidates(p,arm,candidates)
    assert p.snapshot is original


@pytest.mark.parametrize('arm',[0,1])
def test_reverse_uses_completed_feed_without_ik(arm):
    from gento_control.a1_ranking import reverse_feed
    p, candidates, calls = make_planner(arm)
    p.snapshot.update(session_id='session', body=[0.]*6)
    start = p.snapshot['matrices'][arm]
    plans, goals, _ = p.cartesian(arm, candidates[0]['matrix'])
    path = plans[arm]
    p.snapshot['joints'][arm] = path[-1][:]
    p.snapshot['matrices'] = goals
    feed = ('task', arm, 'session', [0.]*6, p.cartesian_rate_limits[arm], start, path, None)
    calls.clear()
    back, targets, _ = reverse_feed(p, arm, 'task', feed)
    assert back[arm] == path[::-1] and targets[arm] == start and not calls
    for invalid in (None, ('old', *feed[1:]), ('task', 1-arm, *feed[2:]),
                    ('task', arm, 'old', *feed[3:])):
        with pytest.raises(ValueError, match='mismatch'):
            reverse_feed(p, arm, 'task', invalid)
    p.snapshot['body'][0] = 1.
    with pytest.raises(ValueError, match='Body moved'):
        reverse_feed(p, arm, 'task', feed)
    p.snapshot['body'][0] = 0.
    p.snapshot['joints'][arm][0] += 1.
    with pytest.raises(ValueError, match='Arm moved'):
        reverse_feed(p, arm, 'task', feed)


def test_two_attempt_limit_only_applies_to_a1_feed_preflight(monkeypatch):
    from gento_control.cartesian import RateExceeded
    p, options, _ = make_planner(0)
    events = []
    p.on_retime = events.append

    def over_limit(*args):
        exc = RateExceeded(0, 1, 'joint_acceleration', [31.], 30.)
        exc.time_scale = 1.05
        raise exc

    monkeypatch.setattr('gento_control.cartesian._sample', over_limit)
    with pytest.raises(ValueError, match='No feasible A1'):
        rank_candidates(p, 0, options)
    assert [e['will_retry'] for e in events] == [True, False]*2
    events.clear()
    with pytest.raises(RateExceeded):
        p.cartesian(0, options[0]['position2_matrix'])
    assert [e['will_retry'] for e in events] == [True]*5 + [False]


@pytest.mark.parametrize('feasible', [0, 1, None])
def test_preview_translates_both_targets_without_execution(monkeypatch, feasible):
    from gento_control import a1_ranking
    p, candidates, _ = make_planner(0)
    p.snapshot['body_matrix'] = [[1., 0., 0., 100.]]
    p.snapshot['arm_bases_in_body'] = [[[0., -1., 0., 0.]]]
    p.c.sdk_length_to_m = .001
    original = copy.deepcopy(candidates)
    calls = []

    def rank(planner, arm, virtual, *, preview):
        assert preview
        calls.append(virtual)
        if len(calls)-1 != feasible:
            raise ValueError('No feasible A1 orientation: IK failed')

    monkeypatch.setattr(a1_ranking, 'rank_candidates', rank)
    reason = ValueError('No feasible A1 orientation: arm0 IK failed')
    assert a1_ranking.preview_torso_x(p, 0, candidates, [.15, .05], reason) == feasible
    assert candidates == original
    assert len(calls) == (1 if feasible == 0 else 2)
    for trial, displacement in zip(calls, [50., -50.]):
        for key in ('matrix', 'position2_matrix'):
            assert trial[0][key][1][3] == pytest.approx(original[0][key][1][3]+displacement)
    assert a1_ranking.preview_torso_x(p, 0, candidates, [.15], ValueError(str(reason)+' SDK=-12')) is None
