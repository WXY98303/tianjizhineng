"""The sole SDK owner: serialized RPC, validated execution and independent stops."""
import ctypes
import copy
import json
import math
import threading
import time
import uuid
from pathlib import Path
from dataclasses import asdict
from types import SimpleNamespace

import rclpy
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.task import Future
from std_msgs.msg import String, Empty
from rcl_interfaces.msg import ParameterDescriptor
from gento_interfaces.srv import DriverQuery
from gento_interfaces.action import ExecuteTrajectory

from .config import DEFAULTS
from .conversions import finite
from .engine import Engine
from .native_ik import bind_native_ik
from .sdk_ops import tracking_sample
from .safety import validate_goal, line_error, EntryStateChanged
from .body_kinematics import LunaBodyKinematics, pose_error
from .body_cartesian import plan_body_line
from .body_home import SETTLE_S, home_x_limits, check_home_x


BODY_STREAM_MAX_DELAY_S = 0.100


def body_point_due(started, index, now):
    scheduled = started + index / 50.
    if now > scheduled + BODY_STREAM_MAX_DELAY_S:
        raise RuntimeError(
            f'Body Cartesian command stream fell behind schedule: index={index}, '
            f'delay_ms={(now - scheduled) * 1000:.3f}, limit_ms={BODY_STREAM_MAX_DELAY_S * 1000:.0f}')
    return now >= scheduled


class BodyStreamTiming:
    """Task-local, bounded timings. No per-point I/O on the command path."""

    def __init__(self):
        self.entered = None
        self.current = {}
        self.previous = {}
        self.peaks = {}

    def record(self, key, seconds):
        ms = seconds * 1000.
        self.current[key] = ms
        if ms > self.peaks.get(key, -1.):
            self.peaks[key] = ms

    def begin(self, entered, locked, started):
        self.previous, self.current = self.current, {}
        self.record('sdk_lock_wait', locked - entered)
        self.work_start = max(locked, started)
        if entered < started:
            # The first callback validates the plan before playback starts.
            self.record('startup', started - locked)
            return
        if self.entered is not None:
            self.record('tick_interval', entered - self.entered)
        self.entered = entered

    def mark(self, key):
        now = time.monotonic()
        self.record(key, now - self.last)
        self.last = now

    def summary(self):
        return {name: {k: round(v, 3) for k, v in values.items()}
                for name, values in [('peak_ms', self.peaks), ('previous_ms', self.previous),
                                     ('current_ms', self.current)]}


def wire_json(value):
    # The common finite case needs no recursive Python copy.
    try:
        return json.dumps(value, allow_nan=False)
    except ValueError:
        pass
    # Preserve invalid controller telemetry as null in diagnostic JSON, not NaN tokens.
    def clean(item):
        if isinstance(item,float) and not math.isfinite(item):return None
        if isinstance(item,dict):return {k:clean(v) for k,v in item.items()}
        if isinstance(item,(list,tuple)):return [clean(v) for v in item]
        return item
    return json.dumps(clean(value),allow_nan=False)


class Bridge(Node):
    def __init__(self, hardware=None):
        super().__init__('gento_driver')
        for key,value in DEFAULTS.items(): self.declare_parameter(key,value,ParameterDescriptor(read_only=True))
        self.c=SimpleNamespace(**{key:self.get_parameter(key).value for key in DEFAULTS})
        if self.get_parameter('use_sim_time').value: raise ValueError('Real hardware requires wall clock')
        import ipaddress
        self.c.ip=str(ipaddress.IPv4Address(self.c.ip))
        values=[self.c.speed,self.c.acc,self.c.timeout,self.c.tolerance,
                self.c.publish_rate,self.c.command_max_age,self.c.sdk_length_to_m,self.c.cartesian_path_tolerance,
                self.c.cartesian_speed,self.c.cartesian_angular_speed,self.c.cartesian_joint_speed,self.c.cartesian_joint_acc,
                self.c.body_speed,self.c.body_acc,self.c.body_cartesian_speed,self.c.body_cartesian_angular_speed,
                self.c.body_cartesian_joint_speed,self.c.body_cartesian_joint_acc,
                self.c.body_position_tolerance_mm,self.c.body_orientation_tolerance_deg]
        finite(values)
        if min(values)<=0:
            raise ValueError('Hardware limits/configuration must be positive')
        if self.c.speed>100:
            raise ValueError(f'speed must be at most 100%, got {self.c.speed}%')
        for name in ('acc', 'body_speed', 'body_acc'):
            if getattr(self.c, name)>10:
                raise ValueError(f'{name} must be at most 10%, got {getattr(self.c, name)}%')
        if self.c.publish_rate>100:
            raise ValueError(f'publish_rate must be at most 100 Hz, got {self.c.publish_rate} Hz')
        finite([self.c.body_z_min_m,self.c.body_z_max_m])
        if self.c.body_z_min_m>=self.c.body_z_max_m:
            raise ValueError('body_z_min_m must be less than body_z_max_m')
        if self.c.cartesian_execution!='trajectory': raise ValueError('Split execution requires controller trajectory playback')
        frames=[self.c.left_frame,self.c.right_frame,self.c.body_frame]
        if any(not isinstance(f,str) or not f.strip() for f in frames) or len(set(frames))!=3:
            raise ValueError('Arm and body frame names must be nonempty and distinct')
        self.body_geometry=LunaBodyKinematics()
        self.sdk_lock=threading.RLock()
        self.lock=threading.Lock()
        self.stop_event=threading.Event()
        self.session=uuid.uuid4().hex
        self.reserved=None
        self.pending=None
        self.right_pause_task = None
        self.active=None
        self.seen=set()
        self.heartbeat=None
        self.sequence=0
        self.last_publish=0.
        self.latest=None
        self.failed=False
        self.stop_confirmed=False
        self.last_fault=None
        latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.raw_pub=self.create_publisher(String,'/gento_driver/raw_state',1)
        self.status_pub=self.create_publisher(String,'/gento_driver/status',latched)
        if hardware is None:
            from .sdk_loader import load_sdk
            from . import sdk_ops as helpers
            sdk=load_sdk(Path(self.c.sdk_root).expanduser().resolve())
            robot=sdk.GentoRobot()
            hardware=Engine(robot,helpers,bind_native_ik(robot,sdk),self.c)
        self.engine=hardware
        self.engine.c=self.c
        self.engine.control_enabled=self.c.enable_control
        self.engine.cancel_requested=self.stop_event
        try:
            self.engine.connect()
        except Exception:
            self.engine.close()
            raise
        self.create_service(DriverQuery,'/gento_driver/query',self.query)
        self.interrupt_group=ReentrantCallbackGroup()
        self.action=None
        if self.c.enable_control:
            self.create_subscription(Empty,'/gento_driver/stop',self.receive_stop,1,
                                     callback_group=self.interrupt_group)
            # Same mutually exclusive group as tick: never race trajectory upload or finish.
            self.create_subscription(String, '/gento_driver/pause_left_j5', self.pause_left_j5, 1)
            self.create_subscription(String, '/gento_driver/pause_right_j5', self.pause_right_j5, 1,
                                     callback_group=self.interrupt_group)
            self.create_subscription(String,'/gento_driver/heartbeat',self.receive_heartbeat,1,
                                     callback_group=self.interrupt_group)
            self.action=ActionServer(self,ExecuteTrajectory,'/gento_driver/execute',self.execute,
                                    goal_callback=self.accept_goal,cancel_callback=self.cancel_goal,
                                    callback_group=self.interrupt_group)
        self.timer=self.create_timer(.02,self.tick)
        self.status('ready',control_enabled=self.c.enable_control)

    def status(self,state,**details):
        payload={'state':state,'session_id':self.session,**details}
        if self.context.ok(): self.status_pub.publish(String(data=json.dumps(payload)))
        if state=='fault': self.get_logger().error(str(details.get('reason','fault')))
        elif state in ('ready','running','completed','stopped'):self.get_logger().info(state)
        else:self.get_logger().debug(state)

    def snapshot(self, timing=None):
        data=self.engine.robot.get_rt_dict()
        if timing:
            timing.mark('read_rt')
        joints,matrices=self.engine.sample(data)
        body=self.engine.sample_body(data)
        if timing:
            timing.mark('arm_sample_and_fk')
        body_matrix, arm_bases_in_body = self.body_geometry.forward_with_arm_bases(body)
        if timing:
            timing.mark('body_fk')
        head=self.engine.sample_head(data)
        lines=self.active.get('lines',{}) if self.active else {}
        tracking=[tracking_sample(self.engine.robot,a,data['arms'][a]['fb'],joints[a],a in lines) for a in (0,1)]
        if timing:
            timing.mark('head_and_tracking')
        self.sequence+=1
        stamp=self.get_clock().now().to_msg()
        objects=[]
        for obj,source in ((0,data['arms'][0]),(1,data['arms'][1]),(3,data['body']),(2,data.get('head',{}))):
            objects.append({'object_id':obj,'state':self.engine.robot.current_state(obj),
                            'error_code':source.get('state',{}).get('err',0)})
        controller = self.engine.robot.get_sg_dict()
        if timing:
            timing.mark('read_states_and_sg')
        return {'session_id':self.session,'sequence':self.sequence,'stamp':{'sec':stamp.sec,'nanosec':stamp.nanosec},
                'joints':joints,'body':body,'body_matrix':body_matrix,
                'arm_bases_in_body':arm_bases_in_body,
                'head':head,'matrices':matrices,'objects':objects,'tracking':tracking,
                'controller':controller, 'config':vars(self.c),
                'limits':getattr(self.engine,'limits',None),'body_limits':getattr(self.engine,'body_limits',None),
                'head_limits':getattr(self.engine,'head_limits',None),
                'active_task':self.active['goal'].task_id if self.active else None,
                'ready':not self.failed and not self.engine.faulted,
                'heartbeat_task_id':self.heartbeat[1] if self.heartbeat and self.heartbeat[0]==self.session and time.monotonic()-self.heartbeat[2]<1. else None}

    def elbow_model(self, arm):
        """Read actual CCS dimensions through the sole SDK connection; fail closed."""
        from gento_control.elbow import chain
        if type(arm) is not int or arm not in (0, 1):
            raise ValueError('Invalid elbow arm')
        cache = getattr(self, '_elbow_geometry_cache', {})
        key = (self.session, arm)
        if key not in cache:
            ret, kind = self.engine.robot.param_get_int(f'R.A{arm}.BASIC.Type')
            self.engine.h.check(ret, 'Read elbow robot type')
            if kind != 1017:
                raise ValueError('Elbow constraint requires Pilot CCS geometry')
            dimensions = []
            for joint, field in ((0,'D'), (2,'D'), (4,'D'), (3,'A'), (7,'D')):
                self.engine.check_cancel()
                name = (f'R.A{arm}.FLANGE.{field}' if joint == 7
                        else f'R.A{arm}.L{joint}.DH.{field}')
                ret, value = self.engine.robot.param_get_float(name)
                self.engine.h.check(ret, 'Read elbow DH dimensions')
                dimensions.append(value)
            finite(dimensions)
            cache[key] = dimensions
            self._elbow_geometry_cache = cache
        joints, matrices = self.engine.sample()
        model_fk, _ = chain(joints[arm], cache[key])
        if (max(abs(model_fk[i][3]-matrices[arm][i][3]) for i in range(3)) > .1 or
                max(abs(model_fk[i][j]-matrices[arm][i][j]) for i in range(3) for j in range(3)) > 1e-5):
            raise ValueError('Elbow geometry does not match controller FK')
        body = self.engine.sample_body()
        return {'dimensions': cache[key], 'base': self.body_geometry.arm_bases_in_body(body)[arm],
                'scale': self.c.sdk_length_to_m, 'body': body}

    def elbow_guard(self, args, moving):
        arm = args.get('elbow_arm')
        if arm is None:
            return None
        if type(arm) is not int or list(moving) != [arm]:
            raise ValueError('Invalid elbow constraint arm')
        from gento_control.elbow import allowed, limit_y, tip_allowed, validate_tool_offset, constraint_reference
        position2_y_m = args.get('position2_y_m')
        constraint = args.get('y_constraint')
        constraint_reference(position2_y_m, constraint)
        limit_y(arm, position2_y_m)
        offset_m = args.get('tool_tip_offset_z_m')
        validate_tool_offset(offset_m)
        model = self.elbow_model(arm)
        def guard(q):
            if not allowed(q, model, arm, position2_y_m, constraint):
                guard.reason = 'IK elbow Y constraint violated'
                return False
            if not tip_allowed(q, model, arm, position2_y_m, offset_m, constraint):
                guard.reason = 'IK tool-tip Y constraint violated'
                return False
            return True
        return guard

    def query(self,request,response):
        with self.sdk_lock:
            response.session_id=self.session
            try:
                if request.operation!='snapshot' and request.session_id!=self.session:
                    raise ValueError('Stale session')
                if len(request.payload)>65536: raise ValueError('RPC payload too large')
                args=json.loads(request.payload or '{}')
                if not isinstance(args,dict): raise ValueError('Expected RPC object')
                if request.operation=='snapshot':
                    result=self.snapshot()
                    if (args.get('include_body_rates',False) and self.c.enable_control
                            and not self.active and not self.failed and not self.engine.faulted):
                        result['body_rate_limits']=self.engine.read_body_rate_limits()
                    if (args.get('include_head_rates',False) and self.c.enable_control
                            and not self.active and not self.failed and not self.engine.faulted):
                        result['head_rate_limits']=self.engine.read_head_rate_limits()
                    if (args.get('include_arm_limits',True) and self.c.enable_control
                            and not self.active and not self.failed and not self.engine.faulted):
                        result['controller_limits']=self.engine.read_cartesian_rate_limits([0,1])
                else:
                    self.engine.require_control()
                    if self.active or self.reserved: raise ValueError('Driver busy')
                    self.engine.check_cancel()
                    if request.operation=='body_ik':
                        target_z_mm=float(args['matrix'][2][3])
                        if (not math.isfinite(target_z_mm) or
                                not self.c.body_z_min_m*1000<=target_z_mm<=self.c.body_z_max_m*1000):
                            raise ValueError(f'Body IK target z must be within '
                                             f'[{self.c.body_z_min_m}, {self.c.body_z_max_m}] m in {self.c.body_frame}')
                        model=LunaBodyKinematics(self.engine.body_limits)
                        solved=model.inverse(args['matrix'],args['reference'],
                                             max_joint_delta_deg=None,
                                             checkpoint=self.engine.check_cancel)
                        self.engine.check_cancel()
                        if not solved.success:
                            raise ValueError(f'Body IK failed: {solved.message}; '
                                             f'position_error_mm={solved.position_error_mm:.6f}; '
                                             f'orientation_error_deg={solved.orientation_error_deg}')
                        actual_z_mm=model.forward(solved.joints_deg)[2][3]
                        if not self.c.body_z_min_m*1000<=actual_z_mm<=self.c.body_z_max_m*1000:
                            raise ValueError('Body IK solution z exceeds configured height range')
                        result=asdict(solved)
                    elif request.operation=='body_cartesian':
                        current=self.snapshot()
                        reference=args['reference']
                        finite(reference)
                        if len(reference)!=6 or max(abs(a-b) for a,b in zip(reference,current['body']))>.2:
                            raise ValueError('Body moved since Cartesian planning request')
                        rates=self.engine.read_body_rate_limits()
                        path,info=plan_body_line(current,args['matrix'],rates,self.engine.check_cancel)
                        result={'path':path.get(3,[]),'info':info}
                    elif request.operation=='elbow_model':
                        result=self.elbow_model(args['arm'])
                    elif request.operation=='ik':
                        matrices,starts,moving=args['matrices'],args['starts'],args['moving']
                        if len(matrices)!=2 or len(starts)!=2 or not moving or len(set(moving))!=len(moving) or any(a not in (0,1) for a in moving):
                            raise ValueError('Invalid IK inputs')
                        for matrix in matrices:
                            if len(matrix)!=4 or any(len(row)!=4 for row in matrix): raise ValueError('Invalid pose matrix')
                            finite([x for row in matrix for x in row])
                        for q in starts:
                            if len(q)!=7: raise ValueError('Invalid IK reference')
                            finite(q)
                        guard=self.elbow_guard(args,moving)
                        result=(self.engine.solve(matrices,starts,moving,guard=guard) if guard is not None
                                else self.engine.solve(matrices,starts,moving))
                    elif request.operation=='ik_endpoint':
                        arm=args['arm']
                        matrix=args['matrix']
                        reference=args['reference']
                        if arm not in (0,1) or len(matrix)!=4 or any(len(row)!=4 for row in matrix):
                            raise ValueError('Invalid arm endpoint IK request')
                        if len(reference)!=7:
                            raise ValueError('Expected seven reference joints')
                        finite([x for row in matrix for x in row]+reference)
                        current=self.snapshot()
                        if max(abs(a-b) for a,b in zip(reference,current['joints'][arm]))>.2:
                            raise ValueError('Arm moved since endpoint IK request; replan required')
                        guard=self.elbow_guard(args,[arm])
                        result=(self.engine.solve_endpoint(arm,matrix,reference,guard=guard) if guard is not None
                                else self.engine.solve_endpoint(arm,matrix,reference))
                    elif request.operation=='fk':
                        joints=args['joints']
                        if len(joints)!=2 or any(len(q)!=7 for q in joints):raise ValueError('Expected two seven-joint vectors')
                        for q in joints:finite(q)
                        result=[self.engine.h.fk(self.engine.robot,a,joints[a]) for a in (0,1)]
                    elif request.operation in ('reset','object_reset','reconnect'):
                        if self.stop_event.is_set(): raise ValueError('Stop pending')
                        self.stop_confirmed=False
                        result=(self.engine.reconnect() if request.operation=='reconnect' else
                                self.engine.reset_errors() if request.operation=='reset' else self.engine.reset_object_error(args['object']))
                        self.failed=self.engine.faulted
                        self.last_fault=None
                        self.session=uuid.uuid4().hex
                        self.seen.clear()
                        self.timer.reset()
                        response.session_id=self.session
                        self.status('ready' if not self.failed else 'fault',reason='Recovery completed' if not self.failed else 'Object is IDLE; full reset required')
                    else: raise ValueError('Unsupported driver operation')
                response.success=True
                response.result=json.dumps(result)
            except Exception as exc:
                response.error=str(exc)
                if request.operation in ('reset','object_reset','reconnect') and self.engine.faulted:
                    self.failed=True
                    self.status('fault',reason=str(exc))
            return response

    def receive_heartbeat(self,msg):
        try:
            if len(msg.data)>1024:return
            value=json.loads(msg.data)
            if not isinstance(value,dict) or type(value.get('stamp_ns')) is not int:return
            age=self.get_clock().now().nanoseconds-int(value['stamp_ns'])
            if (value['session_id']==self.session and isinstance(value['task_id'],str) and
                    len(value['task_id'])<=128 and 0<=age<=500000000):
                if self.heartbeat and self.heartbeat[:2]==(value['session_id'],value['task_id']) and int(value['stamp_ns'])<=self.heartbeat[3]:
                    return
                self.heartbeat=(value['session_id'],value['task_id'],time.monotonic(),int(value['stamp_ns']))
        except (ValueError,KeyError,TypeError): pass

    def alive(self,goal):
        value=self.heartbeat
        return value is not None and value[:2]==(goal.session_id,goal.task_id) and time.monotonic()-value[2]<1.

    def accept_goal(self,goal):
        with self.lock:
            if (not self.c.enable_control or self.failed or self.engine.faulted or self.stop_event.is_set()
                    or self.reserved or len(self.seen)>=4096 or goal.session_id!=self.session or goal.task_id in self.seen):
                return GoalResponse.REJECT
            if not goal.task_id or len(goal.task_id)>128: return GoalResponse.REJECT
            self.right_pause_task = None
            self.reserved=goal.task_id
            return GoalResponse.ACCEPT

    def receive_stop(self, message, info=None):
        # Latch first: graph lookup and logging must never delay the stop request.
        self.stop_event.set()
        gid = bytes(info.publisher_gid) if info is not None else None
        source = {'kind': 'topic', 'publisher_gid': gid.hex() if gid is not None else None, 'nodes': []}
        try:
            for endpoint in self.get_publishers_info_by_topic('/gento_driver/stop'):
                if gid is not None and bytes(endpoint.endpoint_gid) == gid:
                    source['nodes'].append(endpoint.node_namespace.rstrip('/') + '/' + endpoint.node_name)
        except Exception as exc:
            source['lookup_error'] = str(exc)
        self.get_logger().warning('Stop request received: ' + json.dumps(source))

    def cancel_goal(self,handle):
        self.stop_event.set()
        task = getattr(getattr(handle, 'request', None), 'task_id', None)
        self.get_logger().warning('Stop request received: ' + json.dumps(
            {'kind': 'action_cancel', 'task_id': task}))
        return CancelResponse.ACCEPT

    async def execute(self,handle):
        future=Future()
        with self.lock: self.pending=(handle,future)
        return await future

    def finish(self,success,reason,details=None):
        active=self.active
        if active is None: return
        if active.get('restore_ratios'):
            try:
                # Restoration must also run when stop/cancel is already latched.
                self.engine.set_arm_ratios(active['restore_ratios'],allow_cancel=False)
            except Exception as exc:
                success=False
                reason+=f'; speed ratio restoration failed: {exc}'
                self.failed=True
                details = {}  # Failed restoration must never authorize replanning.
                try:self.emergency_stop()
                except Exception as stop_exc:reason+=f'; stop failed: {stop_exc}'
                self.status('fault',task_id=active['goal'].task_id,reason=reason)
        if success:
            diagnostics = {'body_timing': active['timing'].summary()} if 'timing' in active else {}
            self.status('completed', task_id=active['goal'].task_id,
                        max_line_error_m=active['max_error'], **diagnostics)
        elif (details or {}).get('code') in ('left_j5_paused', 'right_j5_paused'):
            self.status('paused', task_id=active['goal'].task_id)
        handle=active['handle']
        result=ExecuteTrajectory.Result(success=success,message=reason,details=json.dumps(details or {}))
        try:
            if handle.is_cancel_requested: handle.canceled()
            elif success: handle.succeed()
            else: handle.abort()
        except Exception: pass
        active['future'].set_result(result)
        with self.lock:
            # A confirmed pre-execution entry refusal has not consumed the task.
            if not (details or {}).get('retryable_entry', False):
                self.seen.add(active['goal'].task_id)
            self.reserved=None
        self.active=None

    def start_pending(self):
        with self.lock:
            pending=self.pending
            self.pending=None
        if pending is None: return
        handle,future=pending
        goal=handle.request
        self.active={'handle':handle,'future':future,'goal':goal,'started':time.monotonic(),'settled':None}
        try:
            self.engine.require_control()
            if self.failed or self.engine.faulted: raise ValueError('Driver fault is latched')
            self.engine.check_cancel()
            if not self.alive(goal): raise ValueError('Control heartbeat unavailable')
            self.status('validating',task_id=goal.task_id)
            snapshot=self.snapshot()
            controlled=(0,1,2,3) if self.c.enable_head_control else (0,1,3)
            if any(o['object_id'] in controlled and (o['state'] not in (0,1) or o['error_code']) for o in snapshot['objects']):
                raise ValueError('Controlled object has a fault or unsupported mode')
            plans,lines=validate_goal(goal,snapshot,self.engine,self.get_clock().now().nanoseconds)
            self.active.update(plans=plans,lines=lines,max_error={a:0. for a in lines})
            if 3 not in plans and 2 not in plans:
                self.active['body_start']=list(snapshot['body'])
            self.engine.active=True
            if 2 in plans:
                if self.engine.robot.current_state(2)!=1: raise ValueError('Head not in POSITION')
                self.engine.check_cancel()
                self.engine.h.check(self.engine.robot.runtime_set_joint_pos_cmd(2,plans[2][0]+[0.]),
                                    'Head position command')
                self.active['head_next_index']=1
            elif 3 in plans:
                self.active['body_goal_matrix']=self.body_geometry.forward(plans[3][-1])
                if self.engine.robot.current_state(3)!=1: raise ValueError('Body not in POSITION')
                self.engine.check_cancel()
                if len(plans[3]) > 1 and 3 not in lines:
                    caps = self.engine.read_body_rate_limits()
                    fresh = self.snapshot()
                    if not self.alive(goal) or handle.is_cancel_requested:
                        raise ValueError('Body home cancelled or control heartbeat lost')
                    if any(o['state'] not in (0, 1) or o['error_code']
                           for o in fresh['objects'] if o['object_id'] in controlled):
                        raise ValueError('Fault before body home')
                    if self.engine.robot.current_state(3) != 1:
                        raise ValueError('Body left POSITION before home')
                    for i, actual in enumerate(fresh['body']):
                        entry = (plans[3][0][i] - actual) * 50
                        following = (plans[3][1][i] - plans[3][0][i]) * 50
                        if (abs(entry) > caps['speed'][i] or
                                max(abs(entry), abs(following - entry)) * 50 > caps['acceleration'][i]):
                            raise ValueError(f'Body joint {i+1} moved during home planning')
                    self.check_playback_ratios(fresh)
                    self.active['home_x_limits'] = home_x_limits(
                        (snapshot['body_matrix'], snapshot['arm_bases_in_body']),
                        self.body_geometry.forward_with_arm_bases(plans[3][-1]))
                    self.active['home_stops'] = plans[3].stops
                    self.get_logger().info(f"Body home staged: points={len(plans[3])}, "
                                           f"x_limits_mm={self.active['home_x_limits']}")
                    self.engine.check_cancel()
                first_send = time.monotonic()
                self.engine.h.check(self.engine.robot.runtime_set_joint_pos_cmd(3,plans[3][0]),'Body position command')
                if len(plans[3]) > 1:
                    self.active['body_next_index'] = 1
                    timing = self.active['timing'] = BodyStreamTiming()
                    timing.record('send_point', time.monotonic() - first_send)
            else:
                self.status('uploading',task_id=goal.task_id)
                for arm,points in plans.items():
                    if self.engine.robot.current_state(arm)!=1: raise ValueError('Arm not in POSITION')
                    flat=[v for q in points for v in q]
                    self.engine.upload_trajectory(arm,(ctypes.c_double*len(flat))(*flat),len(points))
                self.engine.check_cartesian_controller_ratios()
                self.engine.check_uploaded_trajectories(plans)
                # Upload may block: validate actual entry and heartbeat again before RunTraj.
                fresh=self.snapshot()
                validate_goal(goal,fresh,self.engine,self.get_clock().now().nanoseconds,check_freshness=False)
                # Vendor MoveL example sets global ratios to 100% during playback
                # so firmware does not re-limit an already time-parameterized path.
                # Keep the measured low-speed limits for every trajectory check.
                limits=copy.deepcopy(self.engine.cartesian_rate_limits)
                restore={a:list(goal.controller_ratios[i*2:i*2+2]) for i,a in enumerate(plans)}
                self.active['restore_ratios']=restore
                self.active['playback_ratios']={a:[100.,100.] for a in plans}
                self.engine.set_arm_ratios(self.active['playback_ratios'])
                fresh=self.snapshot()
                validate_goal(goal,fresh,self.engine,self.get_clock().now().nanoseconds,
                              check_freshness=False,planning_limits=limits)
                if any(o['object_id'] in controlled and (o['state'] not in (0,1) or o['error_code']) for o in fresh['objects']):
                    raise ValueError('Controlled object changed mode/faulted before playback')
                self.engine.check_uploaded_trajectories(plans)
                self.check_playback_ratios({'controller':self.engine.robot.get_sg_dict()})
                self.engine.check_cancel()
                if not self.alive(goal): raise ValueError('Control lost during upload')
                mask=sum(1<<a for a in plans)
                # Serialize the playback decision with a pause arriving during upload.
                with self.lock:
                    if self.right_pause_task == goal.task_id:
                        self.begin_right_pause(self.active)
                        self.active['started'] = time.monotonic()
                        return
                    self.active['execution_requested'] = True
                if self.engine.robot.runtime_run_traj(mask)!=mask: raise RuntimeError('Partial trajectory start')
            self.active['started']=time.monotonic()
            self.status('running',task_id=goal.task_id,objects=list(plans))
        except Exception as exc:
            if isinstance(exc, EntryStateChanged) and not self.active.get('execution_requested'):
                # Refusal is recoverable only while nothing has started, no stop
                # or hardware fault is pending, and the controller is stationary.
                try:
                    self.engine.check_cancel()
                    safe = (not self.failed and not self.engine.faulted and
                            not self.stop_event.is_set() and self.alive(goal) and
                            not handle.is_cancel_requested and
                            all(o['state'] in (0,1) and not o['error_code']
                                for o in self.snapshot()['objects'] if o['object_id'] in controlled))
                except Exception:
                    safe = False
                if safe:
                    self.engine.active = False
                    details = {**exc.details, 'retryable_entry': True, 'execution_started': False}
                    self.status('entry_replan_required', task_id=goal.task_id, reason=str(exc), **details)
                    self.finish(False, str(exc), details)
                    return
            self.emergency_stop()
            self.failed=True
            self.status('fault',task_id=goal.task_id,reason=str(exc))
            self.finish(False,str(exc))

    def check_playback_ratios(self,raw):
        active=self.active
        for index,obj in enumerate(active['plans']):
            settings=(raw['controller']['body']['set'] if obj==3 else
                      raw['controller']['head']['set'] if obj==2 else raw['controller']['arms'][obj]['set'])
            expected=active.get('playback_ratios',{}).get(obj,active['goal'].controller_ratios[index*2:index*2+2])
            for cap,key in zip(expected,('vel_ratio','acc_ratio')):
                ratio=float(settings[key])
                if not math.isfinite(ratio) or abs(ratio-cap)>1e-6:
                    raise RuntimeError('Controller ratios changed during execution')

    def pause_right_j5(self, message):
        # Interrupt callback only latches the matching request. SDK calls stay in tick.
        with self.lock:
            if message.data and message.data == self.reserved:
                self.right_pause_task = message.data

    @staticmethod
    def begin_right_pause(active):
        points = active['plans'].get(1)
        if (not points or len(active['plans']) != 1 or active['lines'] or
                any(abs(q[i] - points[0][i]) > .3 for q in points for i in (0, 1, 2, 3, 5, 6))):
            raise RuntimeError('Expected isolated right J5 trajectory')
        active['pause_arm'] = 1
        active['pause_requested'] = time.monotonic()

    def pause_left_j5(self, message):
        active = self.active
        if not active or active['goal'].task_id != message.data or 'pause_requested' in active:
            return
        points = active['plans'].get(0)
        if (not points or len(active['plans']) != 1 or not active.get('execution_requested')
                or active['lines'] or any(abs(points[-1][i] - points[0][i]) > .3
                                          for i in (0, 1, 2, 3, 5, 6))):
            self.stop_event.set()
            return
        active['pause_requested'] = time.monotonic()

    def pause_settled(self, active, raw):
        # Keep the normal fault, heartbeat, ratio and emergency stop checks running.
        arm = active.get('pause_arm', 0)
        mask = 1 << arm
        now = time.monotonic()
        if now - active['pause_requested'] > 1.5:
            raise RuntimeError('J5 trajectory stop not confirmed')
        if 'pause_sent' not in active:
            if self.engine.robot.runtime_stop_traj(mask) != mask:
                raise RuntimeError('J5 trajectory stop rejected')
            active['pause_sent'] = True
            active['settled'] = None
            return False
        if raw['controller']['arms'][arm]['get']['traj_state'] != 0:
            return False
        q = raw['joints'][arm]
        if not all(map(math.isfinite, q)):
            raise RuntimeError('Invalid arm feedback during pause')
        if 'pause_q' not in active or any(abs(x-y) > .02 for x,y in zip(q, active['pause_q'])):
            active['pause_q'] = list(q)
            active['settled'] = None
        return True

    def emergency_stop(self):
        self.stop_confirmed=False
        self.engine.stop(force=True)
        self.stop_confirmed=True

    def check_home_stage(self, active, raw):
        index = active['body_next_index']
        stop = active['home_stops'].get(index)
        if stop is None:
            return
        name, target = stop
        expected = active['plans'][3][index - 1]
        position, angle = pose_error(raw['body_matrix'], target)
        error = max(abs(a - b) for a, b in zip(raw['body'], expected))
        if not (error <= self.c.tolerance and position <= self.c.body_position_tolerance_mm
                and angle <= self.c.body_orientation_tolerance_deg):
            active.pop('home_settled', None)
            return
        now = time.monotonic()
        if now - active.setdefault('home_settled', now) < SETTLE_S:
            return
        del active['home_stops'][index]
        del active['home_settled']
        # Resume on the next period without changing the overall task deadline.
        active['body_stream_start'] = now - (index - 1) / 50.
        self.get_logger().info(f'Body home {name} settled at point {index - 1}')

    def tick(self):
        entered = time.monotonic()
        timing = None
        with self.sdk_lock:
            locked = time.monotonic()
            try:
                if self.stop_event.is_set():
                    self.emergency_stop()
                    self.stop_event.clear()
                    self.failed=True
                    task=self.active['goal'].task_id if self.active else self.reserved
                    self.status('stopped',task_id=task,reason='Stop latched; reset required')
                    self.finish(False,'Stopped')
                self.start_pending()
                if self.active and 'head_next_index' in self.active:
                    active=self.active
                    points=active['plans'][2]
                    index=active['head_next_index']
                    if index<len(points):
                        delay=time.monotonic()-active['started']-index/50.
                        if delay>.04:
                            raise RuntimeError('Head command stream fell behind schedule')
                        if delay>=0:
                            self.engine.check_cancel()
                            self.engine.h.check(self.engine.robot.runtime_set_joint_pos_cmd(2,points[index]+[0.]),
                                                f'Head point {index}')
                            active['head_next_index']=index+1
                if self.active and 'body_next_index' in self.active:
                    active=self.active
                    points=active['plans'][3]
                    index=active['body_next_index']
                    timing = active['timing']
                    timing.begin(entered, locked, active['started'])
                    now = time.monotonic()
                    stream_start = active.get('body_stream_start', active['started'])
                    can_send = index < len(points) and index not in active.get('home_stops', {})
                    if can_send:
                        timing.record('delay', max(0., now - (stream_start + index / 50.)))
                    if can_send and body_point_due(stream_start, index, now):
                        self.engine.check_cancel()
                        sent_at = time.monotonic()
                        self.engine.h.check(self.engine.robot.runtime_set_joint_pos_cmd(3,points[index]),
                                            f'Body Cartesian point {index}')
                        timing.record('send_point', time.monotonic() - sent_at)
                        active['body_next_index']=index+1
                    timing.last = time.monotonic()
                raw = self.snapshot(timing) if timing else self.snapshot()
                self.latest=raw
                if self.active:
                    active=self.active
                    if not self.alive(active['goal']): raise RuntimeError('Control heartbeat timed out')
                    if time.monotonic()-active['started']>self.c.timeout: raise TimeoutError('Execution timeout')
                    controlled=(0,1,2,3) if self.c.enable_head_control else (0,1,3)
                    if any(o['object_id'] in controlled and (o['state']==100 or o['error_code']) for o in raw['objects']):
                        raise RuntimeError('Controlled object fault during execution')
                    if 'body_start' in active and max(abs(a-b) for a,b in zip(raw['body'],active['body_start']))>.2:
                        raise RuntimeError('Body moved during arm execution; frame transform is stale')
                    done=True
                    for obj,points in active['plans'].items():
                        if self.engine.robot.current_state(obj)!=1: raise RuntimeError(f'object{obj} left POSITION')
                        q=raw['head'] if obj==2 else raw['body'] if obj==3 else raw['joints'][obj]
                        done=done and max(abs(x-y) for x,y in zip(q,points[-1]))<=self.c.tolerance
                        if obj==2:
                            done=done and active['head_next_index']>=len(points)
                        if obj==3 and 'body_next_index' in active:
                            done=done and active['body_next_index']>=len(points)
                        if obj==3:
                            if 'home_x_limits' in active:
                                check_home_x((raw['body_matrix'], raw['arm_bases_in_body']),
                                             active['home_x_limits'], self.c.body_position_tolerance_mm,
                                             'feedback')
                                self.check_home_stage(active, raw)
                            position_error,orientation_error=pose_error(raw['body_matrix'],active['body_goal_matrix'])
                            active['body_pose_error']={'position_mm':position_error,'orientation_deg':orientation_error}
                            done=done and position_error<=self.c.body_position_tolerance_mm and orientation_error<=self.c.body_orientation_tolerance_deg
                        if obj in (0,1): done=done and raw['controller']['arms'][obj]['get']['traj_state']==0
                        if obj in active['lines']:
                            measured=raw['body_matrix'] if obj==3 else raw['matrices'][obj]
                            scale=.001 if obj==3 else self.c.sdk_length_to_m
                            error,_=line_error(measured,*active['lines'][obj],scale)
                            active['max_error'][obj]=max(active['max_error'][obj],error)
                            if error>self.c.cartesian_path_tolerance:
                                reason=f'object{obj} TCP line error {error:.6f} m'
                                if obj!=3:
                                    tracking=raw['tracking'][obj]
                                    if tracking.get('available') and tracking.get('command_matrix') is not None:
                                        commanded,_=line_error(tracking['command_matrix'],*active['lines'][obj],self.c.sdk_length_to_m)
                                        following=max(abs(v) for v in tracking['following_error_deg'])
                                        reason+=f'; controller_command_line_error={commanded:.6f} m; max_joint_following_error={following:.4f} deg'
                                raise RuntimeError(reason)
                    self.check_playback_ratios(raw)
                    if timing:
                        timing.mark('checks')
                    if self.right_pause_task == active['goal'].task_id and 'pause_requested' not in active:
                        self.begin_right_pause(active)
                    pausing = 'pause_requested' in active
                    if pausing:
                        done = self.pause_settled(active, raw)
                    active['settled']=(active['settled'] or time.monotonic()) if done else None
                    if active['settled'] is not None and time.monotonic()-active['settled']>=.5:
                        if pausing:
                            self.engine.check_cancel()
                        self.engine.active=False
                        if pausing:
                            side = 'right' if active.get('pause_arm') == 1 else 'left'
                            self.finish(False, f'{side} J5 paused', {'code': f'{side}_j5_paused'})
                        else:
                            self.finish(True,'Completed',{'max_line_error_m':active['max_error'],
                                                      'body_pose_error':active.get('body_pose_error')})
                    elif self.active:
                        feedback=ExecuteTrajectory.Feedback(state='running',progress=-1.)
                        self.active['handle'].publish_feedback(feedback)
                        if timing:
                            timing.mark('action_feedback')
                if time.monotonic()-self.last_publish>=1/self.c.publish_rate:
                    self.last_publish=time.monotonic()
                    if self.context.ok():
                        message = String(data=wire_json(raw))
                        if timing:
                            timing.mark('serialize')
                        self.raw_pub.publish(message)
                        if timing:
                            timing.mark('publish')
                if timing:
                    timing.record('tick_work', time.monotonic() - timing.work_start)
            except Exception as exc:
                try:
                    if not self.stop_confirmed or self.engine.active:self.emergency_stop()
                except Exception as stop_exc: self.get_logger().error(str(stop_exc))
                self.failed=True
                if 'raw' in locals() and self.context.ok():
                    self.raw_pub.publish(String(data=wire_json(raw)))
                task=self.active['goal'].task_id if self.active else None
                if self.last_fault!=str(exc) or self.active:
                    diagnostics = {'body_timing': timing.summary()} if timing else {}
                    self.status('fault', task_id=task, reason=str(exc), **diagnostics)
                    if timing:
                        self.get_logger().error(f'Body timing task={task} {diagnostics}')
                self.last_fault=str(exc)
                self.finish(False,str(exc))
                # Keep servicing stop requests and collecting feedback while motion stays latched.

    def close(self):
        self.timer.cancel()
        self.stop_event.set()
        with self.sdk_lock:
            try:
                if self.engine.active:self.emergency_stop()
            finally:
                try:self.finish(False,'Driver shutting down')
                finally:
                    try:self.engine.close()
                    finally:
                        with self.lock:
                            if self.pending:
                                handle,future=self.pending
                                try:handle.abort()
                                except Exception:pass
                                future.set_result(ExecuteTrajectory.Result(success=False,message='Driver shutting down',details='{}'))
                                self.pending=None



def main(args=None):
    rclpy.init(args=args)
    node=None
    executor=MultiThreadedExecutor(num_threads=3)
    try:
        node=Bridge()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
    finally:
        if node:
            try:node.close()
            except Exception as exc:node.get_logger().error(f'Shutdown could not confirm safe state: {exc}')
        executor.shutdown()
        if node: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
