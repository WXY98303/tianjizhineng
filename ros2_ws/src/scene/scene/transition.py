"""Two-arm external support and axial regrasp, in body_base."""
import math
import time

from .action_parameters import grasp_home_lift
from .geometry import compose_pose, joint5_restore_waypoints, quaternion_multiply, relative_pose


def other(side):
    return 'right' if side == 'left' else 'left'


def inverse(q):
    return (-q[0], -q[1], -q[2], q[3])


def angle_deg(q):
    return math.degrees(2 * math.atan2(math.hypot(*q[:3]), abs(q[3])))


def flange_pose(node, side):
    message = node.current_arm_pose(side)
    if message is None:
        raise ValueError(f'Fresh {side} flange required for workpiece alignment')
    pose = message.pose
    return (tuple(getattr(pose.position, axis) for axis in 'xyz'),
            tuple(getattr(pose.orientation, axis) for axis in 'xyzw'))


def axial_target(relative_q, yaw_deg, current_j5, limit_deg):
    """R_FW' = Rz(-delta) R_FW. Only full turns give equivalent fits."""
    x, y, z, w = relative_q
    if not all(map(math.isfinite, relative_q)) or math.hypot(w, z) < 1e-8:
        raise ValueError('Cannot align opposed workpiece and tool axes with J5')
    nominal = current_j5 + math.radians(yaw_deg) + 2 * math.atan2(z, w)
    wrapped = math.remainder(nominal, math.tau)
    limit = math.radians(limit_deg)
    goal = max(-limit, min(limit, wrapped))
    half = (current_j5 - goal) / 2
    predicted = quaternion_multiply((0., 0., math.sin(half), math.cos(half)), relative_q)
    return goal, predicted


def residual_deg(relative_q, yaw_deg):
    half = math.radians(yaw_deg) / 2
    return angle_deg(quaternion_multiply((0., 0., math.sin(half), math.cos(half)), relative_q))


def handover_steps(source, *, before_alignment=False):
    receiver = other(source)
    # The receiver goes directly from the retreat pose to its alignment preset.
    return_step = ('handover_return', source) if before_alignment else ('dual_pre', 'pre')
    return [('body_joints', 'body_home'), ('handover_source', source),
            ('handover_receiver', receiver), ('handover_approach', receiver),
            ('handover_grasp', receiver), ('handover_release', source),
            ('handover_retreat', receiver), return_step]


class Alignment:
    GRIPPER_TIMEOUT_S = 1.0

    def __init__(self, node, array_type):
        def array(name, size, default=None):
            values = node.declare_parameter(name, array_type if default is None else default).value
            if values is None or len(values) != size or not all(map(math.isfinite, values)):
                raise ValueError(f'{name} requires {size} finite values')
            return tuple(values)

        def number(name, default, low, high):
            value = node.declare_parameter(name, default).value
            if not low <= value <= high:
                raise ValueError(f'{name} must be within [{low}, {high}]')
            return value

        self.transition = {}
        self.holder = {}
        self.handover_return = {}
        self.yaw = {}
        self.targets = {}
        self.tolerances = {}
        for side in ('left', 'right'):
            joints = array(f'{side}_workpiece_transition', 7)
            if any(joints[4:]):
                raise ValueError(f'{side}_workpiece_transition requires J5/J6/J7 zero')
            self.transition[side] = joints
            self.holder[side] = array(f'{side}_pre_workpiece_holder', 7)
            self.handover_return[side] = array(f'{side}_handover_return_joints', 7,
                                                      [0., 0., 0., -1.57, 0., 0., 0.])
            self.yaw[side] = number(f'{side}_place_tool_yaw_deg', 0., -180., 180.)
            target = array(f'{side}_alignment_xyzw', 4)
            norm = math.hypot(*target)
            if abs(norm - 1.) > 1e-5:
                raise ValueError(f'{side}_alignment_xyzw must be a unit quaternion')
            self.targets[side] = tuple(v / norm for v in target)
            self.tolerances[side] = number(f'{side}_alignment_tolerance_deg', 10., .01, 10.)
        self.installation = array('installation_xyzw', 4)
        if abs(math.hypot(*self.installation) - 1.) > 1e-5:
            raise ValueError('installation_xyzw must be a unit quaternion')
        self.lift = number('holder_lift_m', .05, .001, .15)
        self.opening = number('holder_open_m', .040, .005, .098)
        self.clamp = number('holder_clamp_m', 0., 0., self.opening - .003)
        self.regrasp = number('regrasp_open_m', .027, .005, .098)
        self.limit = number('transition_j5_limit_deg', 170., 1., 170.)
        self.max_error = number('max_place_correction_deg', 10., .01, 30.)
        self.ready = set()
        self.fixed_pose = None
        self.owner = None
        self.support_id = None
        self.states = {}
        self.waiting_for_support = False
        self.command = None
        self.recovery_count = 0
        self.recovery = None

    @property
    def turn_step(self):
        return (f'turn_{self.owner}_j5', self.owner)

    def begin(self, node, source, first):
        if node.workpiece_faces[other(source)] is not None:
            raise ValueError('Alignment requires an empty supporting arm')
        back = node.workpiece_faces[source] == 'back'
        self.owner = other(source) if back else source
        self.turn_before_clamp = (self.owner == 'left' or
                                  getattr(node, 'grasp_photo_preset', 'body_photo1') == 'body_photo2')
        helper = other(self.owner)
        self.ready.clear()
        self.fixed_pose = None
        self.support_id = None
        self.waiting_for_support = False
        node.place_mode = 'align_first' if first else 'align_remaining'
        node.place_active = True
        node.place_actions = handover_steps(source, before_alignment=True) if back else [('body_joints', 'body_home')]
        if first and grasp_home_lift(node) > 0.:
            node.place_actions.insert(0, ('grasp_home_lift', 'body'))
        node.place_actions.append(('align_owner', self.owner))
        self.owner_j5 = 0.
        self.recovery_count = 0
        self.recovery = None
        self.turn_grip_id = None
        node.place_actions.append((f'plan_{self.owner}_turn', self.owner))
        node.place_actions.extend([
            ('align_helper', helper),
            ('holder_open', helper), ('holder_up', helper), ('holder_clamp', helper),
            ('owner_release', self.owner), ('align_j5', self.owner),
            ('owner_regrasp', self.owner), ('holder_release', helper),
            ('holder_down', helper), ('holder_reset', helper), ('dual_pre', 'pre')])
        node.state = 'next'
        node.next_at = time.monotonic() + .2
        node.report('alignment_started', arm=self.owner, helper=helper, first=first, back=back)

    def feedback(self, side, *, allow_wait=False):
        stamp, state = self.states.get(side, (0., None))
        if state is None:
            raise ValueError(f'Missing {side} gripper feedback for alignment')
        age = time.monotonic() - stamp
        if not state.valid or state.error_code or not state.enabled or not math.isfinite(state.position_m):
            raise ValueError(f'Invalid {side} gripper feedback for alignment: valid={state.valid} '
                             f'enabled={state.enabled} error_code={state.error_code} '
                             f'position_m={state.position_m} command_id={state.command_id}')
        if age >= self.GRIPPER_TIMEOUT_S:
            raise ValueError(f'Stale {side} gripper feedback for alignment: age={age:.3f}s '
                             f'command_id={state.command_id}')
        # During inner grip changes wait for a recent hold before advancing.
        if allow_wait and age > .5:
            return None
        return state

    @staticmethod
    def torque_hold(state):
        return state.target_active and (getattr(state, 'torque_holding', False) or
                                        getattr(state, 'torque_cycle_completed', False))

    @staticmethod
    def pick_done(state):
        return state.target_active and (Alignment.torque_hold(state) or
                                       getattr(state, 'torque_cycle_completed', False))

    @staticmethod
    def current_hold(state):
        return ((state.target_active and state.current_limit_reached and state.holding_position) or
                (getattr(state, 'torque_expanding', False) and Alignment.torque_hold(state)))

    @staticmethod
    def inner_done(state, target):
        return (Alignment.current_hold(state) or
                (state.target_active and state.at_target and
                 abs(state.position_m - target) <= .002 and
                 abs(state.target_position_m - target) <= .002))

    def check_support(self, node=None):
        if self.support_id is None:
            return True
        side = other(self.owner)
        # Only an already-issued inner grip command may wait, never arm motion.
        pending = node.gripper_pending if node is not None else None
        can_wait = (pending and node.state == 'gripper_waiting' and pending[0] == self.owner
                    and pending[2] in ('owner_release', 'owner_regrasp'))
        state = self.feedback(side, allow_wait=can_wait)
        if state is None:
            if not self.waiting_for_support:
                node.report('alignment_waiting_for_feedback', arm=side, step=pending[2],
                            command_id=self.support_id)
                self.waiting_for_support = True
            return False
        if state.command_id != self.support_id or not self.torque_hold(state):
            raise ValueError(f'External grip lost during workpiece alignment: arm={side} '
                             f'command_id={state.command_id} expected={self.support_id} '
                             f'active={state.target_active} limit={state.current_limit_reached} '
                             f'torque_holding={self.torque_hold(state)} position_m={state.position_m}')
        if self.waiting_for_support and node is not None:
            node.report('alignment_feedback_restored', arm=side, command_id=self.support_id)
            self.waiting_for_support = False
        return True

    def owner_joints(self, node):
        joints = node.current_arm_joints(self.owner)
        expected = list(self.transition[self.owner])
        expected[4] = self.owner_j5
        if joints is None or max(abs(a-b) for a, b in zip(joints, expected)) > .005:
            raise ValueError('Owner is not at calibrated coaxial regrasp position')
        return joints

    def check_owner_grip(self):
        state = self.feedback(self.owner)
        if self.turn_grip_id is not None and state.command_id != self.turn_grip_id:
            raise ValueError(f'{self.owner} gripper command changed during workpiece turn')
        if not self.inner_done(state, self.regrasp):
            raise ValueError(f'{self.owner} inner grip lost during workpiece turn')

    def check_orientation(self, node, orientation):
        error = angle_deg(quaternion_multiply(inverse(self.targets[self.owner]), orientation))
        node.report(f'{self.owner}_alignment_check', frame_id='body_base', workpiece_xyzw=orientation,
                    target_xyzw=self.targets[self.owner], error_deg=error)
        if error > self.tolerances[self.owner] + 1e-9:
            raise ValueError(f'{self.owner} workpiece orientation error {error:.3f} deg')

    def plan_owner_turn(self, node):
        self.check_owner_grip()
        self.turn_grip_id = self.states[self.owner][1].command_id
        joints = self.owner_joints(node)
        relative = node.workpiece_attachments.get(self.owner, (None, None))[1]
        if relative is None:
            raise ValueError(f'Missing {self.owner} workpiece attachment')
        flange = flange_pose(node, self.owner)
        current = compose_pose(*flange, relative)[1]
        if not self.turn_before_clamp:
            return
        if angle_deg(quaternion_multiply(inverse(self.targets[self.owner]), current)) <= self.tolerances[self.owner]:
            return
        # F * Rz(delta) * F_W = target. Project the required rotation onto local Z.
        desired = quaternion_multiply(self.targets[self.owner], inverse(relative[1]))
        delta = quaternion_multiply(inverse(flange[1]), desired)
        if math.hypot(*delta[2:]) < 1e-8:
            raise ValueError(f'{self.owner} workpiece target cannot be reached around tool Z')
        start = joints[4]
        limit = math.radians(self.limit)
        goal = math.remainder(start + 2 * math.atan2(delta[2], delta[3]), math.tau)
        goal = max(-limit, min(limit, goal))
        half = (goal - start) / 2
        rotated = quaternion_multiply(flange[1], (0., 0., math.sin(half), math.cos(half)))
        predicted = quaternion_multiply(rotated, relative[1])
        error = angle_deg(quaternion_multiply(inverse(self.targets[self.owner]), predicted))
        if error > self.tolerances[self.owner] + 1e-9:
            raise ValueError(f'{self.owner} J5 cannot reach workpiece target: residual {error:.3f} deg')
        # Keep limit validation, then issue one absolute J5 target for alignment.
        self.turn_points = joint5_restore_waypoints(start, math.degrees(start - goal))[-1:]
        node.place_actions[1:1] = [self.turn_step] * len(self.turn_points)
        node.report(f'{self.owner}_workpiece_turn_planned', target_rad=goal, residual_deg=error,
                    target_xyzw=self.targets[self.owner], predicted_xyzw=predicted)

    def plan(self, node):
        side = self.owner
        joints = self.owner_joints(node)
        relative = node.workpiece_attachments.get(side, (None, None))[1]
        if relative is None:
            raise ValueError('Full workpiece attachment required for J5 alignment')
        self.goal, predicted = axial_target(relative[1], self.yaw[side], joints[4], self.limit)
        error = residual_deg(predicted, self.yaw[side])
        if error > self.max_error:
            raise ValueError(f'J5 cannot align workpiece: residual {error:.3f} deg')
        # The restore helper takes the angle to undo, not the signed move.
        self.waypoints = joint5_restore_waypoints(joints[4], math.degrees(joints[4] - self.goal))[-1:]
        self.previous = joints[4]
        fixed = compose_pose(*flange_pose(node, side), relative)
        if self.turn_before_clamp:
            self.check_orientation(node, fixed[1])
        self.fixed_pose = fixed
        node.report('alignment_j5_planned', arm=side, target_rad=self.goal,
                    yaw_deg=self.yaw[side], residual_deg=error)

    def joint_target(self, node, kind, side):
        if kind == 'align_owner':
            body = node.current_body_joints()
            if body is None or max(map(abs, body)) > .005:
                raise ValueError('Alignment requires fresh feedback at zero torso joints')
            return self.transition[side]
        if kind == f'turn_{self.owner}_j5':
            self.check_owner_grip()
            joints = self.owner_joints(node)
            self.turn_start = joints[4]
            self.owner_j5 = self.turn_points.pop(0)
            return (*joints[:4], self.owner_j5, *joints[5:])
        if kind == 'align_helper':
            self.check_owner_grip()
            self.owner_joints(node)
            relative = node.workpiece_attachments[self.owner][1]
            current = compose_pose(*flange_pose(node, self.owner), relative)
            if self.turn_before_clamp:
                self.check_orientation(node, current[1])
            return self.holder[side]
        self.check_support()
        joints = node.current_arm_joints(side)
        expected = list(self.transition[side])
        expected[4] = self.previous
        if joints is None or max(abs(a-b) for a, b in zip(joints, expected)) > .005:
            raise ValueError('Coaxial position changed before J5 rotation')
        released = self.feedback(side)
        if not released.at_target or abs(released.position_m) > .002:
            raise ValueError('Inner grip must remain closed during J5 rotation')
        self.segment_start = joints[4]
        self.helper_joints = node.current_arm_joints(other(side))
        self.release_id = released.command_id
        self.previous = self.waypoints.pop(0)
        if self.waypoints:
            node.place_actions.insert(1, ('align_j5', side))
        return (*joints[:4], self.previous, *joints[5:])

    def send_grip(self, node, kind, side):
        self.check_support()
        state = self.feedback(side)
        if kind == 'holder_release':
            owner_state = self.feedback(self.owner)
            if not self.inner_done(owner_state, self.regrasp):
                raise ValueError('Lost inner grip before external release')
        if kind == 'owner_release':
            if self.support_id is None:
                raise ValueError('Missing external grip confirmation')
            self.plan(node)
        if kind == 'owner_regrasp':
            joints = node.current_arm_joints(side)
            if joints is None or abs(joints[4] - self.goal) > .005:
                raise ValueError('J5 did not reach alignment target')
        target = {'holder_open': self.opening, 'holder_clamp': self.clamp, 'owner_release': 0.,
                  'owner_regrasp': self.regrasp, 'holder_release': self.opening,
                  'holder_reset': 0.}[kind]
        if not node.send_gripper(side, target, kind):
            raise ValueError(f'Failed to command {side} at {kind}')
        if kind == 'holder_release':
            self.support_id = None
        self.command = state.command_id
        node.place_step = (kind, side)

    def grip_done(self, node, kind, side, state, at_target):
        if state.command_id <= self.command:
            return False
        if state.command_id != self.command + 1:
            raise ValueError(f'Unexpected {side} gripper command during {kind}')
        if not self.check_support(node):
            return False
        if kind == 'holder_clamp':
            if self.torque_hold(state):
                self.support_id = state.command_id
                return True
            if state.at_target or state.current_limit_reached:
                raise ValueError('External clamp did not establish torque hold')
            return False
        if kind == 'owner_regrasp':
            if not self.inner_done(state, self.regrasp):
                if state.at_target or state.current_limit_reached:
                    raise ValueError('Inner regrasp did not establish current hold')
                return False
            relative = relative_pose(*flange_pose(node, side), *self.fixed_pose)
            error = residual_deg(relative[1], self.yaw[side])
            if error > self.max_error:
                raise ValueError(f'Regrasp orientation error {error:.3f} deg')
            yaw = math.degrees(math.remainder(-2*math.atan2(relative[1][2], relative[1][3]), math.tau))
            node.workpiece_attachments[side] = (yaw, relative)
            node.attached_workpiece = (side, yaw)
            node.workpiece_relative = relative
            node.workpiece_grasp_records.setdefault(side, {})['regrasp_flange_to_workpiece'] = relative
            self.fixed_pose = None
            node.report('alignment_regrasped', arm=side, yaw_deg=yaw, residual_deg=error,
                        flange_to_workpiece=relative)
            return True
        if state.current_limit_reached:
            raise ValueError(f'Unexpected current limit at {kind}')
        return at_target

    def place_orientation(self, node, side, current):
        relative = node.workpiece_attachments[side][1]
        if side not in self.ready or relative is None:
            raise ValueError('Placement requires an aligned workpiece')
        target = quaternion_multiply(self.installation, inverse(relative[1]))
        delta = angle_deg(quaternion_multiply(inverse(current), target))
        node.report('place_orientation_check', arm=side, correction_deg=delta,
                    target_xyzw=target, installation_xyzw=self.installation)
        if delta > self.max_error:
            raise ValueError(f'Placement correction {delta:.3f} deg exceeds {self.max_error} deg')
        return target


class RightClampRecovery:
    """One interruption of left align_j5. Never reset or retry a robot stop."""

    def __init__(self, node):
        self.old_id = node.alignment.support_id
        self.target = node.alignment.clamp
        self.step = 'holder_reclamp'
        self.task = node.waiting_task_id
        self.started = time.monotonic()
        self.paused = False
        self.cleared = False
        self.sent = None

    def observe(self, node, side, state):
        a = node.alignment
        if not state.valid:
            raise ValueError('Invalid gripper feedback during J5 recovery')
        if side == 'left':
            if (state.command_id != a.release_id or state.error_code or not state.enabled
                    or not state.at_target or not math.isfinite(state.position_m) or abs(state.position_m) > .002):
                raise ValueError('Left gripper no longer released during J5 recovery')
            return
        if (not self.cleared and state.command_id == self.old_id and
                state.error_code == 128 and not state.enabled):
            return
        if state.error_code or not state.enabled or not state.homed:
            raise ValueError('Right gripper did not recover or faulted again')
        if state.command_id == self.old_id and not state.target_active:
            if not self.cleared:
                self.cleared = True
                node.report('alignment_right_gripper_cleared', task_id=self.task)
            return
        if self.sent is None or state.command_id != self.old_id + 1:
            raise ValueError('Unexpected right gripper command during J5 recovery')
        if not self.recovered_hold(state) and (state.at_target or state.current_limit_reached):
            raise ValueError('Right reclamp did not establish hold')

    recovered_hold = staticmethod(Alignment.torque_hold)

    def check_pose(self, node):
        a = node.alignment
        left = node.current_arm_joints('left')
        right = node.current_arm_joints('right')
        body = node.current_body_joints()
        if left is None or right is None or body is None or a.helper_joints is None:
            raise ValueError('Missing fresh joint feedback during J5 recovery')
        low, high = sorted((a.segment_start, a.previous))
        if (not low - .005 <= left[4] <= high + .005 or max(map(abs, body)) > .005
                or any(abs(x-y) > .005 for x, y in zip(right, a.helper_joints))
                or any(abs(left[i]-a.transition['left'][i]) > .005 for i in (0, 1, 2, 3, 5, 6))):
            raise ValueError('Arm or torso moved outside interrupted J5 segment')
        return left[4]

    def advance(self, node):
        a = node.alignment
        now = time.monotonic()
        if not self.paused:
            if now - self.started > 2.5:
                raise ValueError('No confirmed J5 pause')
            return False
        if self.sent is None and now - self.started > 6.:
            raise ValueError('Right gripper clear or fresh feedback timed out')
        if not self.cleared:
            return False
        # Serial polling blocks both sides while the gripper clears the fault.
        if self.sent is None:
            for side in ('left', 'right'):
                stamp, _ = a.states[side]
                if stamp <= self.started or now - stamp >= a.GRIPPER_TIMEOUT_S:
                    return False
        owner = getattr(self, 'side', 'right')
        helper = other(owner)
        left = a.feedback(helper)
        right = a.feedback(owner)
        self.observe(node, helper, left)
        self.observe(node, owner, right)
        j5 = self.check_pose(node)
        if self.sent is None:
            if not node.send_gripper(owner, self.target, self.step):
                raise ValueError('Cannot request right reclamp')
            node.state = 'alignment_recovery'
            self.sent = now
            return False
        if now - self.sent > 15.:
            raise ValueError('Right reclamp timed out')
        if right.command_id != self.old_id + 1 or not self.recovered_hold(right):
            return False
        self.resume(node, right, j5)
        node.gripper_pending = None
        node.place_step = None
        node.last_task_id = self.task
        node.waiting_task_id = None
        a.recovery = None
        node.report('alignment_owner_reclamped' if hasattr(self, 'side') else 'alignment_right_reclamped',
                    arm=owner, command_id=right.command_id, j5_rad=j5, step=self.step)
        return True

    def resume(self, node, right, j5):
        a = node.alignment
        # The interrupted segment and possibly its successor are already queued.
        while node.place_actions and node.place_actions[0] == ('align_j5', 'left'):
            node.place_actions.pop(0)
        if not node.place_actions or node.place_actions[0] != ('owner_regrasp', 'left'):
            raise ValueError('Unexpected interrupted alignment sequence')
        a.previous = j5
        if abs(a.goal - j5) > .005:
            a.waypoints = joint5_restore_waypoints(j5, math.degrees(j5 - a.goal))[-1:]
            node.place_actions.insert(0, ('align_j5', 'left'))
        a.support_id = right.command_id


class RightSupportRegraspRecovery(RightClampRecovery):
    """Recover the external support while the stationary left arm regrips."""

    def __init__(self, node):
        super().__init__(node)
        a = node.alignment
        self.paused = True  # J5 already completed. No trajectory to pause or resume.
        self.task = node.last_task_id
        self.pending = node.gripper_pending
        self.original_width = a.feedback('right').position_m
        self.left_id = a.command + 1
        self.left_confirmed = False
        self.step = 'support_reclamp'
        self.check_pose(node)

    def check_pose(self, node):
        a = node.alignment
        left = node.current_arm_joints('left')
        right = node.current_arm_joints('right')
        body = node.current_body_joints()
        if any(q is None or len(q) != size or not all(map(math.isfinite, q))
               for q, size in ((left, 7), (right, 7), (body, 6), (a.helper_joints, 7))):
            raise ValueError('Missing joint feedback during support recovery')
        expected = list(a.transition['left'])
        expected[4] = a.goal
        if (max(map(abs, body)) > .005 or
                any(abs(x-y) > .005 for x, y in zip(left, expected)) or
                any(abs(x-y) > .005 for x, y in zip(right, a.helper_joints))):
            raise ValueError('Arm or torso moved during support recovery')
        return left[4]

    def observe(self, node, side, state):
        a = node.alignment
        if side == 'left':
            if (not state.valid or state.error_code or not state.enabled
                    or not math.isfinite(state.position_m)
                    or state.command_id not in (self.left_id - 1, self.left_id)):
                raise ValueError('Unexpected left grip during support recovery')
            if self.left_done(a, state):
                self.left_confirmed = True
            elif self.left_confirmed:
                raise ValueError('Left inner grip lost during support recovery')
            return
        super().observe(node, side, state)

    def left_done(self, alignment, state):
        return state.command_id == self.left_id and alignment.inner_done(state, alignment.regrasp)

    def advance(self, node):
        now = time.monotonic()
        if now - self.pending[3] > 15.:
            raise ValueError('Inner regrasp timed out during support recovery')
        if self.cleared and not self.left_confirmed:
            if now - self.started > 6.:
                raise ValueError('No confirmed left regrasp during support recovery')
            return False
        if not super().advance(node):
            return False
        # Await a fresh left sample through grip_done, including its attachment
        # and orientation checks. Never publish the original left MOVE again.
        node.gripper_pending = self.pending
        node.place_step = ('owner_regrasp', 'left')
        node.state = 'gripper_waiting'
        return False

    def resume(self, node, right, j5):
        if node.place_actions[:2] != [('owner_regrasp', 'left'), ('holder_release', 'right')]:
            raise ValueError('Unexpected support recovery sequence')
        node.alignment.support_id = right.command_id


class RightOwnerRecovery(RightClampRecovery):
    """Recover the right inner grip before the helper has approached."""

    recovered_hold = staticmethod(Alignment.current_hold)

    def __init__(self, node):
        super().__init__(node)
        a = node.alignment
        self.old_id = a.turn_grip_id
        self.target = a.regrasp
        self.step = 'turn_right_regrasp'
        self.original_width = a.feedback('right').position_m
        self.left_id = a.feedback('left').command_id
        helper = node.current_arm_joints('left')
        if helper is None or not node.place_actions or node.place_actions[0] != a.turn_step:
            raise ValueError('Missing right turn context for recovery')
        self.left_joints = tuple(helper)

    def observe(self, node, side, state):
        if side == 'left':
            if (not state.valid or not state.enabled or state.error_code or
                    state.command_id != self.left_id or not math.isfinite(state.position_m)):
                raise ValueError('Unexpected left gripper change during right turn recovery')
            return
        super().observe(node, side, state)
        if (state.command_id == self.old_id + 1 and node.alignment.current_hold(state)
                and not getattr(state, 'torque_expanding', False)):
            if not math.isfinite(state.position_m) or abs(state.position_m - self.original_width) > .002:
                raise ValueError('Recovered right inner grip differs from original width by over 2 mm')

    def check_pose(self, node):
        a = node.alignment
        left = node.current_arm_joints('left')
        right = node.current_arm_joints('right')
        body = node.current_body_joints()
        if any(q is None or len(q) != size or not all(map(math.isfinite, q))
               for q, size in ((left, 7), (right, 7), (body, 6), (self.left_joints, 7))):
            raise ValueError('Missing fresh joints during right turn recovery')
        low, high = sorted((a.turn_start, a.owner_j5))
        if (not low - .005 <= right[4] <= high + .005 or max(map(abs, body)) > .005
                or any(abs(x-y) > .005 for x, y in zip(left, self.left_joints))
                or any(abs(right[i]-a.transition['right'][i]) > .005 for i in (0, 1, 2, 3, 5, 6))):
            raise ValueError('Arm or torso outside interrupted right turn')
        return right[4]

    def resume(self, node, right, j5):
        a = node.alignment
        if not node.place_actions or node.place_actions[0] != a.turn_step:
            raise ValueError('Unexpected interrupted right turn sequence')
        # Keep the current queue entry and its absolute endpoint, never add the angle twice.
        if abs(a.owner_j5 - j5) <= .005:
            node.place_actions.pop(0)
        else:
            a.turn_points.insert(0, a.owner_j5)
        a.owner_j5 = j5
        a.turn_grip_id = right.command_id


class OwnerPreTurnRecovery(RightClampRecovery):
    """Regrip either owner at rest after align_owner, before planning J5."""

    recovered_hold = staticmethod(Alignment.current_hold)

    def __init__(self, node):
        super().__init__(node)
        a = node.alignment
        self.side = a.owner
        self.plan = (f'plan_{self.side}_turn', self.side)
        if not node.place_actions or node.place_actions[0] != self.plan:
            raise ValueError('Missing pre-turn plan for recovery')
        owner = a.feedback(self.side)
        self.old_id, self.original_width = owner.command_id, owner.position_m
        self.target, self.step = a.regrasp, f'turn_{self.side}_regrasp'
        self.helper_id = a.feedback(other(self.side)).command_id
        left, right, body = (node.current_arm_joints('left'), node.current_arm_joints('right'),
                             node.current_body_joints())
        self.left_joints = tuple(left) if left is not None else None
        self.right_joints = tuple(right) if right is not None else None
        self.body_joints = tuple(body) if body is not None else None
        self.task = node.last_task_id
        self.paused = True
        self.check_pose(node)

    def observe(self, node, side, state):
        if not state.valid:
            raise ValueError('Invalid feedback during pre-turn recovery')
        if side != self.side:
            if (not state.enabled or state.error_code or state.command_id != self.helper_id or
                    not math.isfinite(state.position_m)):
                raise ValueError('Helper gripper changed during pre-turn recovery')
            return
        if (not self.cleared and state.command_id == self.old_id and
                state.error_code == 128 and not state.enabled):
            return
        if state.error_code or not state.enabled or not state.homed:
            raise ValueError('Owner gripper did not recover or faulted again')
        if state.command_id == self.old_id and not state.target_active:
            if not self.cleared:
                node.report('alignment_owner_gripper_cleared', arm=self.side, task_id=self.task)
            self.cleared = True
            return
        if self.sent is None or state.command_id != self.old_id + 1:
            raise ValueError('Unexpected owner command during pre-turn recovery')
        if not self.recovered_hold(state) and (state.at_target or state.current_limit_reached):
            raise ValueError('Owner regrip did not establish current hold')
        if (not getattr(state, 'torque_expanding', False) and self.recovered_hold(state)) and (not math.isfinite(state.position_m) or
                abs(state.position_m - self.original_width) > .002):
            raise ValueError('Recovered owner grip differs from original width by over 2 mm')

    def check_pose(self, node):
        joints = {}
        for side, expected, size in (('left', self.left_joints, 7),
                                     ('right', self.right_joints, 7),
                                     ('body', self.body_joints, 6)):
            current = node.current_body_joints() if side == 'body' else node.current_arm_joints(side)
            if (current is None or expected is None or len(current) != size or len(expected) != size or
                    not all(map(math.isfinite, (*current, *expected))) or
                    any(abs(x-y) > .005 for x, y in zip(current, expected))):
                raise ValueError('Missing joints or motion during pre-turn recovery')
            joints[side] = current
        return joints[self.side][4]

    def resume(self, node, owner, j5):
        if not node.place_actions or node.place_actions[0] != self.plan:
            raise ValueError('Unexpected pre-turn recovery sequence')
        node.alignment.turn_grip_id = owner.command_id
        return True
