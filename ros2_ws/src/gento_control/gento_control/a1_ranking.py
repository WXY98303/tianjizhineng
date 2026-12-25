"""Bounded, read-only comparison of complete A1 approach trajectories."""
import math
import time
import copy


def preflight_grasp(planner, arm, approach, position2):
    """Check only the feed from the virtual approach endpoint."""
    original = planner.snapshot
    try:
        planner.snapshot = copy.deepcopy(original)
        planner.check_cancel()
        if approach.get(arm):
            planner.snapshot['joints'][arm] = list(approach[arm][-1])
        planner.snapshot['matrices'] = planner.rpc('fk', {'joints': planner.snapshot['joints']})
        try:
            plans, _, info = planner.cartesian(arm, position2, max_attempts=2)
            planner.validate_elbow(plans)
        except ValueError as exc:
            raise ValueError(f'A1 preflight feed: {exc}') from exc
        start = planner.snapshot['joints'][arm]
        path = plans.get(arm, [start])
        score_path(path, start, planner.limits[arm], checkpoint=planner.check_cancel)
        return [{'segment': 'feed', 'sample_count': len(path),
                 'planned_duration_s': info['planned_duration_s']}]
    finally:
        planner.snapshot = original


def reverse_feed(planner, arm, task_id, feed):
    """Replay only the immediately preceding successful line, in reverse."""
    snapshot = planner.snapshot
    if not feed or (task_id, arm, snapshot['session_id']) != feed[:3]:
        raise ValueError('A1 feed task, arm or session mismatch')
    _, _, _, body, rates, start, path, constraint = feed
    if max(abs(a-b) for a,b in zip(body, snapshot['body'])) > .2:
        raise ValueError('Body moved since A1 feed')
    if max(abs(a-b) for a,b in zip(path[-1], snapshot['joints'][arm])) > .2:
        raise ValueError('Arm moved since A1 feed')
    if rates != planner.cartesian_rate_limits[arm]:
        raise ValueError('Controller limits changed since A1 feed')
    if constraint is not None:
        planner.configure_elbow(arm, *constraint)
    reverse = path[::-1]
    score_path(reverse, snapshot['joints'][arm], planner.limits[arm], checkpoint=planner.check_cancel)
    goals = list(snapshot['matrices'])
    goals[arm] = start
    return {arm: reverse}, goals, {'path_type': 'a1_reverse_feed', 'feed_task_id': task_id}


def validate_candidates(pose, candidates):
    from .conversions import pose_matrix
    from types import SimpleNamespace
    if not isinstance(candidates,list) or not 1<=len(candidates)<=24:
        raise ValueError('A1 ranking requires 1..24 candidates')
    base=pose_matrix(pose,1.)
    seen=set()
    for candidate in candidates:
        yaw=candidate['yaw_deg'];q=candidate['orientation']
        if isinstance(yaw,bool) or not isinstance(yaw,(int,float)) or not math.isfinite(yaw) or not -180.<=yaw<=180. or yaw in seen:
            raise ValueError('Invalid or duplicate A1 rotation angle')
        seen.add(yaw)
        if len(q)!=4:raise ValueError('Expected candidate xyzw')
        p=SimpleNamespace(position=pose.position,orientation=SimpleNamespace(**dict(zip('xyzw',q))))
        rotation=pose_matrix(p,1.)
        if max(abs(rotation[i][2]-base[i][2]) for i in range(3))>1e-7:
            raise ValueError('A1 candidate must preserve tool +Z direction')
        # Ensure the angle and quaternion describe the same local-Z rotation.
        angle=math.radians(yaw);c=math.cos(angle);sn=math.sin(angle)
        if max(abs(rotation[i][0]-(base[i][0]*c+base[i][1]*sn)) for i in range(3))>1e-7:
            raise ValueError('A1 candidate quaternion does not match its yaw')


def score_path(path, start, limits, model=None, position2_y_m=None, offset_m=None, checkpoint=lambda:None, geometry_samples=None, tip_only=False):
    if not path:
        raise ValueError('Empty A1 candidate trajectory')
    spans=[hi-lo for lo,hi in limits]
    movement=sum(abs(q-s)/span for q,s,span in zip(path[-1],start,spans))/7.
    limit_cost=0.; clearance_cost=0.; min_limit=1.; min_clearance=None
    if model is not None:
        from .elbow import a1_tip_clearance, geometry_points, limit_y, tip_limit_y
        if geometry_samples is not None and len(geometry_samples) != len(path):
            raise ValueError('A1 geometry samples do not match trajectory')
        arm=model['arm']
        elbow_bound = None if tip_only else limit_y(arm, position2_y_m)
        if not tip_only:
            tip_bound = tip_limit_y(arm, position2_y_m)
    for index,q in enumerate(path):
        if index%32==0:checkpoint()
        for value,(lo,hi),span in zip(q,limits,spans):
            margin=min(value-lo,hi-value)/span
            if not math.isfinite(margin) or margin < -1e-9:
                raise ValueError('A1 candidate exceeds measured joint limits')
            min_limit=min(min_limit,margin)
            limit_cost+=(1.-2.*max(0.,margin))**2
        if model is not None:
            elbow_point, tip_point = (geometry_samples[index] if geometry_samples is not None
                                      else geometry_points(q,model,offset_m))
            ey,ty=elbow_point[1],tip_point[1]
            if tip_only:
                clearance = a1_tip_clearance(tip_point, arm)
                if clearance is None:
                    continue
                if clearance <= 0.:
                    raise ValueError('A1 candidate violates tool-tip boundary')
                margins = [clearance]
            else:
                margins = [tip_bound-ty if arm == 0 else ty-tip_bound]
                margins.append(elbow_bound-ey if arm == 0 else ey-elbow_bound)
            for margin in margins:
                if margin < -1e-9:raise ValueError('A1 candidate violates elbow/tool-tip boundary')
                min_clearance=margin if min_clearance is None else min(min_clearance,margin)
                clearance_cost+=.05/(.05+max(0.,margin))
    limit_cost/=len(path)*7.
    clearance_cost=clearance_cost/(len(path)*(1 if tip_only else 2)) if model is not None else 0.
    return {'score':movement+.5*limit_cost+.5*clearance_cost,
            'joint_motion':movement,'joint_limit_penalty':limit_cost,
            'boundary_penalty':clearance_cost,'min_joint_margin_fraction':min_limit,
            'min_boundary_margin_m':min_clearance}


def rank_candidates(planner, arm, candidates, max_seconds=5., *, preview=False):
    if not 1<=len(candidates)<=24:
        raise ValueError('A1 ranking requires 1..24 candidates')
    started=time.perf_counter()
    search_start = time.monotonic()
    feasible = 0
    stop_reason = 'exhausted'
    best=None; summaries=[]
    for candidate in candidates:
        planner.check_cancel()
        if feasible >= 3:
            stop_reason = 'three_feasible'
            break
        if summaries:
            # Keep the original no-solution guard; never discard a partway plan.
            elapsed = time.monotonic() - search_start
            if best is not None and elapsed >= max_seconds:
                stop_reason = 'time_budget'
                break
            if elapsed >= (30. if preview else 45.):
                break
        try:
            plans,info=planner.pose_ptp(arm,candidate['matrix'])
            geometry_samples = []
            planner.validate_elbow(plans, samples=geometry_samples)
            model=dict(planner.elbow_model,arm=arm) if planner.elbow_model is not None else None
            metrics=score_path(plans[arm],planner.snapshot['joints'][arm],planner.limits[arm],
                               model,planner.elbow_position2_y_m,planner.tool_tip_offset_z_m,planner.check_cancel,
                               geometry_samples=geometry_samples if model is not None else None,
                               tip_only=getattr(planner, 'y_constraint', None) == {'mode': 'a1_tip_only'})
            if 'position2_matrix' in candidate:
                segments = preflight_grasp(planner, arm, plans, candidate['position2_matrix'])
                metrics = {**metrics, 'preflight_segments': segments}
            feasible += 1
            key=(metrics['score'],abs(candidate['yaw_deg']),candidate['yaw_deg'])
            summary={'yaw_deg':candidate['yaw_deg'],**metrics}
            if best is None or key<best[0]:best=(key,plans,info,candidate,metrics)
        except ValueError as exc:
            planner.check_cancel()
            if any(term in str(exc).lower() for term in ('disconnected','stale session','driver busy','replan required','session changed')):raise
            summary={'yaw_deg':candidate['yaw_deg'],'rejected':str(exc)[:500]}
        summaries.append(summary)
        if preview and best is not None:
            stop_reason = 'preview_feasible'
            break
    planner.check_cancel()
    if best is None:
        reasons='; '.join(s.get('rejected','') for s in summaries[:3])
        raise ValueError(f'No feasible A1 orientation in {len(summaries)} evaluated candidates: {reasons}')
    _,plans,info,chosen,metrics=best
    info={**info,'a1_choice':{'yaw_deg':chosen['yaw_deg'],'orientation':chosen['orientation'],**metrics},
          'a1_candidates':summaries,'a1_search_complete':len(summaries)==len(candidates),
          'a1_feasible_count':feasible,'a1_search_stop_reason':stop_reason,
          'a1_search_elapsed_s':time.perf_counter()-started}
    return plans,chosen['matrix'],info


def rank_a2_candidates(planner, arm, candidates, max_seconds=45.):
    """Compare only complete PTP approaches to the ordinary A2 hover point."""
    if not 1 <= len(candidates) <= 24:
        raise ValueError('A2 ranking requires 1..24 candidates')
    deadline = time.monotonic() + max_seconds
    best = None
    summaries = []
    for candidate in candidates:
        planner.check_cancel()
        if summaries and time.monotonic() >= deadline:
            break
        yaw = candidate['yaw_deg']
        deviation = abs(math.remainder(yaw, 180.)) if candidate.get('radial_pick') else 0.
        if best is not None and deviation > best[0][0]:
            summaries.append({'yaw_deg': yaw, 'skipped': 'smaller radial deviation feasible'})
            continue
        try:
            plans, info = planner.pose_ptp(arm, candidate['matrix'])
            start = planner.snapshot['joints'][arm]
            path = plans.get(arm, [start])
            score_path(path, start, planner.limits[arm], checkpoint=planner.check_cancel)
            spans = [hi-lo for lo, hi in planner.limits[arm]]
            total = sum(abs(b-a)/span for qa,qb in zip([start]+path, path)
                        for a,b,span in zip(qa,qb,spans)) / 7.
            key = (deviation, total, abs(yaw), yaw)
            summary = {'yaw_deg': candidate['yaw_deg'], 'joint_motion': total,
                       'segments': 1, 'sample_count': len(path)}
            if best is None or key < best[0]:
                best = (key, (plans, info), candidate, summary)
        except ValueError as exc:
            planner.check_cancel()
            if any(term in str(exc).lower() for term in
                   ('disconnected', 'stale session', 'driver busy', 'replan required', 'session changed')):
                raise
            summary = {'yaw_deg': candidate['yaw_deg'], 'rejected': str(exc)[:500]}
        summaries.append(summary)
    planner.check_cancel()
    if best is None:
        reasons = '; '.join(s.get('rejected','') for s in summaries[:3])
        raise ValueError(f'No feasible A2 orientation (arm{arm} IK/path): {reasons}')
    _, (plans, info), chosen, metrics = best
    choice = {'yaw_deg': chosen['yaw_deg'], 'orientation': chosen['orientation'],
              'score': metrics['joint_motion'], **metrics}
    return plans, chosen['matrix'], {**info, 'a1_choice': choice,
        'a2_candidates': summaries, 'a2_search_complete': len(summaries) == len(candidates),
        'a2_rank_scope': 'approach_only'}


def preview_torso_x(planner, arm, candidates, options, failure):
    """Return only the index of a feasible rigid X translation, never a trajectory."""
    reason = str(failure)
    if (not reason.startswith('No feasible A1 orientation') or 'SDK=-12' in reason
            or not ('IK' in reason or 'exceeds limits' in reason)):
        return None
    snapshot = planner.snapshot
    current_x = snapshot['body_matrix'][0][3] * .001
    base = snapshot['arm_bases_in_body'][arm]
    for index, x in enumerate(options):
        planner.check_cancel()
        dx = x - current_x
        if not .0001 < abs(dx) <= .101:
            continue
        # Translate both targets by -dx in body_base, expressed in SDK axes.
        virtual = copy.deepcopy(candidates)
        for candidate in virtual:
            for key in ('matrix', 'position2_matrix'):
                for i in range(3):
                    candidate[key][i][3] -= base[0][i] * dx / planner.c.sdk_length_to_m
        try:
            rank_candidates(planner, arm, virtual, preview=True)
        except ValueError as exc:
            if not str(exc).startswith('No feasible A1 orientation') or 'SDK=-12' in str(exc):
                raise
            continue
        return index
    return None
