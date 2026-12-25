"""Compare original vision poses for planning failures and completed pick attempts."""
import math


class RepeatedPickGuard:
    def __init__(self):
        self.last = None
        self.pending = None
        self.count = 0

    @staticmethod
    def record(phase, label, pose):
        position, orientation = pose
        return (phase, 'back' if '背面' in label else 'front', tuple(position), tuple(orientation))

    def differences(self, record):
        if self.last is None or self.last[:2] != record[:2]:
            return math.inf, math.inf
        return pose_difference(self.last, record)

    def matches(self, record, distance_m, angle_deg):
        distance, angle = self.differences(record)
        return distance <= distance_m + 1e-12 and angle <= angle_deg + 1e-9

    def begin(self, record):
        self.pending = record

    def complete(self, distance_m, angle_deg):
        if self.pending is None:
            return
        self.count = self.count + 1 if self.matches(self.pending, distance_m, angle_deg) else 1
        self.last, self.pending = self.pending, None


def retry_guard(node):
    guard = getattr(node, 'repeated_pick_guard', None)
    if guard is None:
        node.repeated_pick_guard = guard = RepeatedPickGuard()
    return guard


def retry_tolerances(node):
    return (getattr(node, 'pick_retry_position_tolerance_m', .020),
            getattr(node, 'pick_retry_orientation_tolerance_deg', 10.))


def pose_difference(previous, record):
    distance = math.dist(previous[2], record[2])
    qa, qb = previous[3], record[3]
    dot = abs(sum(a*b for a, b in zip(qa, qb)))
    dot /= math.sqrt(sum(a*a for a in qa) * sum(b*b for b in qb))
    angle = math.degrees(2 * math.acos(min(1., dot)))
    return distance, angle


def failed_pose_match(node, record):
    """Failure keys use the selected arm instead of the photo phase."""
    tolerance_m, tolerance_deg = retry_tolerances(node)
    for previous, flow in getattr(node, 'failed_grasp_poses', ()):
        if previous[:2] != record[:2]:
            continue
        distance, angle = pose_difference(previous, record)
        if distance <= tolerance_m + 1e-12 and angle <= tolerance_deg + 1e-9:
            return flow, distance, angle
    return None


def remember_failed_pose(node, side, reason):
    record = getattr(node, 'active_grasp_pose', None)
    if record is None or record[0] != side:
        return
    if not hasattr(node, 'failed_grasp_poses'):
        node.failed_grasp_poses = []
    node.failed_grasp_poses.append((record, node.grasp_flow))
    node.report('grasp_failure_recorded', arm=side, flow=node.grasp_flow,
                face=record[1], position2_m=record[2], count=len(node.failed_grasp_poses),
                reason=reason)
