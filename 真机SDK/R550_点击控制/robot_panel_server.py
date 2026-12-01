#!/usr/bin/env python3
"""Local-only ROS 2 panel backend. Reach over an authenticated SSH tunnel.

HTTP threads enqueue commands; only the ROS thread touches ROS objects.
The independent guard still owns /cmd_vel. This is not a hardware stop.
"""
import argparse
import hmac
import ipaddress
import json
import math
import os
import queue
import secrets
import signal
import socket
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from field_navigation import MIN_SPEED, POSE_AGE, Navigation
from field_route import MIN_PEER_SEPARATION
from r550_supervised_check import GUARD_PROFILE, GUARD_STATUS_MAX_AGE, GUARD_STATUS_SOCKET, MAX_LINEAR_SPEED, STATUS

ROBOT_IP = str(ipaddress.IPv4Address(os.environ.get('R550_ROBOT_IP', '192.168.31.212')))
PANEL_PORT = int(os.environ.get('R550_PANEL_PORT', '18876'))
CENTER_PORT = int(os.environ.get('R550_CENTER_PORT', '18879'))
PANEL_HOSTS = (f'127.0.0.1:{PANEL_PORT}', f'localhost:{PANEL_PORT}')
PANEL_ORIGINS = tuple('http://' + host for host in PANEL_HOSTS)
CENTER_ORIGINS = tuple(
    f'http://{host}:{port}'
    for port in dict.fromkeys((18879, CENTER_PORT))
    for host in ('127.0.0.1', 'localhost')
)

LEASE = .60
PLAN_TIMEOUT = 2.5
PREPARED_PLAN_TTL = 4.
NAV_STATUS_FIELDS = ('ready','reason','ticket','robot','heading_offset_rad',
                     'navigation_available','navigation_preflight','navigation_in_place',
                     'navigation_jes_trial','navigation_max_speed','phase','action_id')


def guard_compatible(status, received_at, now):
    return (isinstance(status, dict) and 0 <= now-received_at < GUARD_STATUS_MAX_AGE
            and status.get('profile') == GUARD_PROFILE and status.get('max_speed') == MAX_LINEAR_SPEED)


def parse_guard_status(raw, now):
    try:
        status = json.loads(raw)
    except (ValueError, TypeError):
        return None
    if not isinstance(status,dict) or status.get('state') not in ('ARMED','DISARMED'):
        return None
    stamp = status.get('t')
    if type(stamp) not in (int,float) or not 0 <= now-stamp < GUARD_STATUS_MAX_AGE:
        return None
    return status


def read_guard_socket(receiver, current):
    latest = current
    for _ in range(16):
        try:
            raw = receiver.recv(2048)
        except BlockingIOError:
            break
        status = parse_guard_status(raw,time.monotonic())
        if (status is not None and status.get('profile') == GUARD_PROFILE
                and (latest is None or status['t'] >= latest['t'])):
            latest = status
    return latest


def guard_diagnostic(status, received_at, now):
    if not isinstance(status, dict):
        return '未收到保护状态'
    return (f"profile={status.get('profile', '缺失')}, "
            f"max_speed={status.get('max_speed', '缺失')}, "
            f"state={status.get('state', '缺失')}, "
            f"状态年龄={max(0., now-received_at):.2f}秒")


def validate_move(data):
    direction = data.get('direction')
    speed = data.get('speed')
    if direction not in ('forward', 'backward', 'left', 'right', 'backward_left', 'backward_right'):
        raise ValueError('请选择面板上的六个移动方向之一')
    if isinstance(speed, bool) or not isinstance(speed, (float, int)):
        raise ValueError('速度必须是数字')
    if not math.isfinite(speed) or not MIN_SPEED <= speed <= MAX_LINEAR_SPEED:
        raise ValueError(f'速度范围为 {MIN_SPEED:.2f}～{MAX_LINEAR_SPEED:.2f} m/s')
    duration = data.get('duration')
    if isinstance(duration, bool) or not isinstance(duration, (float, int)):
        raise ValueError('运动时间必须是数字')
    if not math.isfinite(duration) or duration <= 0 or not math.isfinite(duration+time.monotonic()+1.):
        raise ValueError('运动时间必须是有限的正数秒')
    if data.get('supervised') is not True:
        raise ValueError('先确认现场停车方法和净空')
    # Left/right describe the travel path relative to the vehicle's initial
    # heading. Reversing to the left requires clockwise yaw (nose swings right).
    angular = {'forward': 0., 'backward': 0., 'left': .30, 'right': -.30,
               'backward_left': -.30, 'backward_right': .30}[direction]
    reversing = direction in ('backward', 'backward_left', 'backward_right')
    return (-float(speed) if reversing else float(speed), angular), float(duration)


class ActionState:
    """Pure timing/state logic, exercised without a vehicle."""
    def __init__(self):
        self.phase = 'IDLE'
        self.reason = '等待连接检查'
        self.heartbeat_at = None
        self.deadline = 0.
        self.command = (0., 0.)
        self.low_since = None
        self.settle_deadline = None
        self.action_id = 0
        self.move_ticket = secrets.token_urlsafe(18)
        self.duration = .70
        self.estop_latched = False
        self.navigation = None

    def heartbeat(self, now):
        self.heartbeat_at = now

    def lease_fresh(self, now):
        return self.heartbeat_at is not None and now-self.heartbeat_at <= LEASE

    def begin(self, now, command, duration=.70, navigation=None):
        if self.estop_latched:
            raise ValueError('紧急停止已锁定，请先确认停稳并手动解除')
        if self.phase != 'IDLE':
            raise ValueError('请等待上一次动作停稳')
        if not self.lease_fresh(now):
            raise ValueError('页面心跳中断，请重新连接检查')
        if not math.isfinite(duration) or duration <= 0 or not math.isfinite(now+duration+1.):
            raise ValueError('运动时间必须是有限的正数秒')
        self.duration = duration
        self.navigation = navigation
        self.phase, self.reason = 'ARMING', '检查并使能这一次短动作'
        self.command = command
        self.deadline = now + 2. # Configure guard then acknowledge arm; no motion yet.
        self.action_id += 1
        self.move_ticket = secrets.token_urlsafe(18)

    def armed(self, now):
        if self.phase != 'ARMING' or now > self.deadline or not self.lease_fresh(now):
            return False
        self.phase = 'MOVING'
        self.reason = '正在跟踪场地路径' if self.navigation else f'执行 {self.duration:.2f} 秒动作'
        self.deadline = now + self.duration
        return True

    def stop(self, now, reason, arrived=False):
        if self.navigation:
            self.navigation.stopping(reason, arrived)
        # Invalidates any movement HTTP request sent before this stop.
        self.move_ticket = secrets.token_urlsafe(18)
        self.phase, self.reason = 'STOPPING', reason
        self.command = (0., 0.)
        self.low_since = None
        self.settle_deadline = now + 4.

    def emergency(self, now):
        self.estop_latched = True
        self.stop(now, '紧急停止已锁定；确认停稳后手动解除')

    def reset_emergency(self, now, stationary):
        if not stationary or self.phase != 'IDLE':
            raise ValueError('必须先确认反馈停稳且保护已锁定，才能解除紧停')
        self.estop_latched = False
        self.stop(now, '手动解除紧停；重新确认零速，不自动继续动作')

    def fault(self, reason):
        if self.navigation and self.navigation.phase in ('running', 'stopping'):
            self.navigation.phase, self.navigation.reason = 'stopped', reason
        self.move_ticket = secrets.token_urlsafe(18)
        self.phase, self.reason = 'FAULT', reason
        self.command = (0., 0.)

    def output(self, now, stationary=None):
        if self.phase in ('ARMING', 'MOVING'):
            if not self.lease_fresh(now):
                self.stop(now, '页面心跳中断，已请求停车')
            elif now >= self.deadline:
                self.stop(now, ('到点运行超时，已请求停车' if self.navigation else '点动时间结束，已请求停车')
                          if self.phase == 'MOVING' else '使能响应超时，已请求停车')
        if self.navigation and self.phase in ('ARMING', 'MOVING'):
            command, reason, arrived = self.navigation.command(now, stationary)
            if reason:
                self.stop(now, reason, arrived)
            elif self.phase == 'MOVING':
                return command
        return self.command if self.phase == 'MOVING' else (0., 0.)

    def settle(self, now, fresh_low, disarmed):
        if self.phase != 'STOPPING':
            return
        self.low_since = (self.low_since if self.low_since is not None else now) if fresh_low else None
        if self.low_since is not None and now-self.low_since >= .5 and disarmed:
            self.phase, self.reason = 'IDLE', '里程计已低速静止，请同时目视确认停稳'
            self.settle_deadline = None
            if self.navigation:
                self.navigation.settled(now)
        elif now >= self.settle_deadline:
            self.fault('未确认停车，请现场检查并使用实体停机装置')


class Controller:
    def __init__(self, folder):
        from field_navigation import load_calibration
        self.folder = folder
        self.field_config = None
        try:
            self.field_config = json.loads((folder/'field_navigation.json').read_text(encoding='utf-8'))
            self.calibration = None if os.environ.get('R550_DISABLE_NAVIGATION') == '1' else load_calibration(folder)
        except (OSError, ValueError, KeyError):
            self.calibration = None
        self.requests = queue.Queue(maxsize=16)
        self.lock = threading.Lock()
        self.plan_lock = threading.Lock()
        self.prepared_plan = None
        self.snapshot = {'ready': False, 'phase': 'STARTING', 'reason': '正在连接 ROS', 'moving': False}
        self.quit = threading.Event()
        self.emergency_event = threading.Event()
        self.started = threading.Event()
        self.error = None
        self.last_http = time.monotonic()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def request(self, op, data):
        if op == 'estop':
            self.emergency_event.set()
            return {'ok': True, 'message': '已接收紧急停止请求'}
        if op == 'nav-prepare':
            return self.prepare_navigation(data)
        started = time.monotonic()
        timeout = .32 if op in ('navigate', 'nav-pose') else 1.0
        deadline = started+timeout
        prepared = None
        if op == 'navigate':
            # The HTTP thread plans before queuing an action. The control loop
            # continues reading protection, odometry and emergency requests.
            calibration = self.calibration
            if calibration is None:
                return {'ok': False, 'error': '车端缺少场地配置'}
            try:
                if 'plan_id' in data:
                    with self.lock:
                        plan = self.prepared_plan
                        if (plan is None or plan[0] != data['plan_id'] or plan[1] != data.get('ticket')
                                or plan[2] < started or plan[4] is not calibration):
                            raise ValueError('规划已失效，请重新开始到点')
                        self.prepared_plan = None
                    navigation = plan[3]
                    navigation.refresh_start(data.get('pose'),started,calibration,data.get('peers'))
                else:
                    navigation = Navigation(data,started,calibration,lambda: time.monotonic() >= deadline-.025)
            except (ValueError, RuntimeError) as exc:
                return {'ok': False, 'error': str(exc)}
            if time.monotonic() >= deadline:
                return {'ok': False, 'error': '路径检查已超时，未启动，请重新开始到点'}
            prepared = (navigation, calibration)
        reply = queue.Queue(maxsize=1)
        item = (op, data, reply, deadline, prepared)
        self.requests.put_nowait(item)
        try:
            return reply.get(timeout=1.1)
        except queue.Empty:
            return {'ok': False, 'error': '控制线程未及时响应；请检查现场'}

    def prepare_navigation(self, data):
        calibration = self.calibration
        if calibration is None:
            return {'ok': False, 'error': '车端缺少场地配置'}
        if not self.plan_lock.acquire(blocking=False):
            return {'ok': False, 'error': '正在计算上一条路线，请稍候'}
        try:
            ticket = data.get('ticket')
            if ticket is None or self.status().get('ticket') != ticket:
                raise ValueError('车辆动作已变化，请重新开始到点')
            started = time.monotonic()
            deadline = started+PLAN_TIMEOUT
            navigation = Navigation(data,started,calibration,lambda: time.monotonic() >= deadline-.06)
            now = time.monotonic()
            if now >= deadline:
                raise ValueError('路径计算已超时，未启动')
            with self.lock:
                if self.snapshot.get('ticket') != ticket or self.calibration is not calibration:
                    raise ValueError('车辆动作或标定已变化，请重新开始到点')
                plan_id = secrets.token_urlsafe(18)
                self.prepared_plan = (plan_id,ticket,now+PREPARED_PLAN_TTL,navigation,calibration)
            return {'ok': True, 'plan_id': plan_id, 'ticket': ticket}
        except (ValueError,RuntimeError) as exc:
            return {'ok': False, 'error': str(exc)}
        finally:
            self.plan_lock.release()

    def status(self):
        with self.lock:
            return dict(self.snapshot)

    def run(self):
        from field_navigation import PeerPoseError, PoseJumpError, finite
        node = None
        rclpy = None
        pub = None
        state = ActionState()
        guard_proc = None
        guard_log = None
        guard_socket = None
        guard_socket_path = self.folder/GUARD_STATUS_SOCKET
        socket_bound = False
        try:
            import rclpy
            from rclpy.signals import SignalHandlerOptions
            from geometry_msgs.msg import Twist
            from nav_msgs.msg import Odometry
            from std_msgs.msg import String
            from std_srvs.srv import Trigger
            from rcl_interfaces.srv import SetParameters
            from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            node = rclpy.create_node('r550_click_panel')
            guard_socket = socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
            if guard_socket_path.is_socket():
                guard_socket_path.unlink()
            guard_socket.bind(str(guard_socket_path))
            socket_bound = True
            guard_socket_path.chmod(0o600)
            guard_socket.setblocking(False)
            odom, guard = [None,0.], [None,0.]
            legacy_guard = None
            def on_odom(msg):
                v = msg.twist.twist
                odom[:] = [(v.linear.x, v.linear.y, v.angular.z), time.monotonic()]
            def on_legacy_guard(msg):
                nonlocal legacy_guard
                status = parse_guard_status(msg.data,time.monotonic())
                if status is not None and (legacy_guard is None or status['t'] >= legacy_guard['t']):
                    legacy_guard = status

            def refresh_guard(allow_legacy=False):
                current = read_guard_socket(guard_socket,guard[0])
                if allow_legacy and (current is None or current.get('profile') != GUARD_PROFILE):
                    current = legacy_guard
                if current is not None:
                    guard[:] = [current,current['t']]

            node.create_subscription(Odometry, '/odom', on_odom, 1)
            legacy_subscription = node.create_subscription(String,STATUS,on_legacy_guard,1)
            def spin_for(seconds):
                until = time.monotonic()+seconds
                while time.monotonic() < until and not self.quit.is_set():
                    rclpy.spin_once(node, timeout_sec=.02)
                    for _ in range(8):
                        rclpy.spin_once(node, timeout_sec=0.)
                    refresh_guard(allow_legacy=True)
            from chassis_bootstrap import ensure_chassis
            ensure_chassis(node, spin_for, self.quit, self.folder)
            spin_for(2.)
            pubs = node.get_publishers_info_by_topic('/cmd_vel')
            if len(pubs) == 1 and pubs[0].node_name == 'r550_supervised_check_guard':
                # DDS discovery and the first status callback are asynchronous.
                # Do not mistake delayed status discovery for an old guard.
                until = time.monotonic()+4.
                while time.monotonic() < until and not self.quit.is_set():
                    spin_for(.03)
                    if guard[0] is not None and time.monotonic()-guard[1] < GUARD_STATUS_MAX_AGE:
                        break
                if guard[0] is None or time.monotonic()-guard[1] >= GUARD_STATUS_MAX_AGE:
                    raise RuntimeError('保护节点存在但没有新鲜状态；保留现有保护。'+guard_diagnostic(guard[0],guard[1],time.monotonic()))
            # Only replace our own idle guard. Never terminate another controller.
            if (len(pubs) == 1 and pubs[0].node_name == 'r550_supervised_check_guard'
                    and not guard_compatible(guard[0],guard[1],time.monotonic())):
                if node.get_publishers_info_by_topic('/r550_supervised_check/input'):
                    raise RuntimeError('旧保护仍有控制输入；请先停止并关闭旧控制窗口')
                low_since = None
                until = time.monotonic()+2.
                while time.monotonic() < until:
                    spin_for(.03)
                    now = time.monotonic()
                    low = odom[0] is not None and now-odom[1] < .3 and all(math.isfinite(v) and abs(v) <= .015 for v in odom[0])
                    low_since = (low_since if low_since is not None else now) if low else None
                    if low_since is not None and now-low_since >= .5:
                        break
                if low_since is None or time.monotonic()-low_since < .5:
                    raise RuntimeError('未确认小车静止，不能升级旧保护。请先现场停车')
                stopper = node.create_client(Trigger, '/r550_supervised_check/stop')
                if not stopper.wait_for_service(timeout_sec=1.):
                    raise RuntimeError('旧保护停止服务未就绪')
                stop_sent_at = time.monotonic()
                stopped = stopper.call_async(Trigger.Request())
                until = time.monotonic()+1.
                while not stopped.done() and time.monotonic() < until:
                    spin_for(.02)
                if not stopped.done() or not stopped.result() or not stopped.result().success:
                    raise RuntimeError('未收到旧保护停车确认')
                until = time.monotonic()+2.
                while time.monotonic() < until and not self.quit.is_set():
                    spin_for(.03)
                    if (guard[0] and guard[0].get('state') == 'DISARMED'
                            and stop_sent_at <= guard[1]
                            and time.monotonic()-guard[1] < GUARD_STATUS_MAX_AGE):
                        break
                else:
                    raise RuntimeError('旧保护尚未锁定停车')
                old_pids = []
                expected = str(self.folder/'r550_supervised_check.py').encode()
                for proc in Path('/proc').iterdir():
                    if proc.name.isdigit():
                        try:
                            args = (proc/'cmdline').read_bytes().split(b'\x00')
                            if expected in args and b'--guard' in args:
                                old_pids.append(int(proc.name))
                        except (OSError, PermissionError):
                            pass
                if len(old_pids) != 1:
                    raise RuntimeError('无法确认旧保护归属；保留旧保护，停止升级')
                os.kill(old_pids[0], signal.SIGINT)
                until = time.monotonic()+6.
                while time.monotonic() < until:
                    spin_for(.15)
                    if not node.get_publishers_info_by_topic('/cmd_vel'):
                        break
                pubs = node.get_publishers_info_by_topic('/cmd_vel')
                if pubs:
                    raise RuntimeError('旧保护尚未退出，请等几秒后重新连接')
                # Drop callbacks/status left over from the process just replaced.
                guard[:] = [None, 0.]
            node.destroy_subscription(legacy_subscription)
            if not pubs:
                # Current attempt only; don't repeat historical tracebacks in errors.
                guard_log = open(self.folder/'guard.log', 'w')
                guard_proc = subprocess.Popen(
                    [sys.executable, '-u', str(self.folder/'r550_supervised_check.py'), '--guard'],
                    stdin=subprocess.DEVNULL, stdout=guard_log, stderr=subprocess.STDOUT,
                    start_new_session=True)
                # Wait for real status, not a fixed sleep after spawning.
            elif len(pubs) != 1 or pubs[0].node_name != 'r550_supervised_check_guard':
                raise RuntimeError('存在其他 /cmd_vel 控制程序，请先关闭它')
            pub = node.create_publisher(Twist, '/r550_supervised_check/input', 1)
            arm = node.create_client(Trigger, '/r550_supervised_check/arm')
            stop = node.create_client(Trigger, '/r550_supervised_check/stop')
            configure = node.create_client(SetParameters, '/r550_supervised_check_guard/set_parameters')
            until = time.monotonic()+13.
            while time.monotonic() < until and not self.quit.is_set():
                spin_for(.03)
                if guard_proc is not None and guard_proc.poll() is not None:
                    log_path = self.folder/'guard.log'
                    detail = log_path.read_text(errors='replace')[-1800:] if log_path.exists() else '没有保护日志'
                    raise RuntimeError('保护程序启动退出：'+detail)
                now = time.monotonic()
                if guard_compatible(guard[0],guard[1],now) and arm.service_is_ready() and stop.service_is_ready() and configure.service_is_ready():
                    break
            else:
                raise RuntimeError('等待保护状态/服务超时；'+guard_diagnostic(guard[0],guard[1],time.monotonic())+'。请检查车端 guard.log；未允许任何运动。')
            if self.quit.is_set():
                raise RuntimeError('连接启动已取消')
            arm_future = None
            configure_future = None
            arm_action = None
            stop_future = None
            last_stop_call = 0.
            last_topology = 0.
            topology_error = None
            ready_since = None
            jog_odom = None
            last_jog_odom_at = None
            guard_stop = None
            state.stop(time.monotonic(), '连接建立，先请求零速并确认停稳')

            def topology():
                ins = node.get_publishers_info_by_topic('/r550_supervised_check/input')
                outs = node.get_publishers_info_by_topic('/cmd_vel')
                subs = node.get_subscriptions_info_by_topic('/cmd_vel')
                if len(ins) != 1 or ins[0].node_name != node.get_name():
                    return '发现重复点动输入，请关闭其他点动程序'
                if len(outs) != 1 or outs[0].node_name != 'r550_supervised_check_guard':
                    return '保护发布者异常，或存在其他速度发布者'
                if len(subs) != 1 or subs[0].node_name != 'wheeltec_robot':
                    return '厂家底盘驱动未就绪或存在重复订阅'
                return None

            while not self.quit.is_set():
                rclpy.spin_once(node, timeout_sec=.01)
                for _ in range(8):
                    rclpy.spin_once(node, timeout_sec=0.)
                refresh_guard()
                now = time.monotonic()
                if self.emergency_event.is_set():
                    self.emergency_event.clear()
                    state.emergency(now)
                if now-last_topology >= .20:
                    topology_error = topology()
                    last_topology = now
                odom_fresh = (odom[0] is not None and now-odom[1] < .30
                              and all(math.isfinite(x) for x in odom[0]))
                low = odom_fresh and all(abs(x) <= .015 for x in odom[0])
                guard_fresh = guard_compatible(guard[0],guard[1],now)
                disarmed = guard_fresh and guard[0].get('state') == 'DISARMED'
                health = (None if odom_fresh else '里程计缺失或过期') or (None if guard_fresh else '保护状态缺失或过期') or topology_error
                ready_since = (ready_since if ready_since is not None else now) if low and disarmed and not health else None

                for _ in range(8):
                    try:
                        op, data, reply, deadline, prepared = self.requests.get_nowait()
                    except queue.Empty:
                        break
                    result = {'ok': True}
                    try:
                        # Stop is always honored. Expired motion is never queued for later.
                        if op != 'stop' and time.monotonic() > deadline:
                            raise ValueError('请求已过期，请重新点击')
                        if op == 'heartbeat':
                            state.heartbeat(now)
                        elif op == 'nav-pose':
                            nav = state.navigation
                            result['relay_active'] = False
                            if (nav and nav.phase in ('running', 'stopping') and
                                    type(data.get('action')) is int and data['action'] == state.action_id):
                                result['relay_active'] = True
                                try:
                                    nav.update(data, now, self.calibration)
                                except PeerPoseError as exc:
                                    if nav.phase == 'running':
                                        state.stop(now, str(exc)+'，已请求停车')
                                except PoseJumpError:
                                    if nav.phase == 'running':
                                        state.stop(now, '动捕位姿跳变，已请求停车')
                                except ValueError:
                                    nav.rejected_poses += 1  # Keep the independent pose-expiry deadline.
                        elif op == 'configure-heading':
                            angle = data.get('heading')
                            if ROBOT_IP != '192.168.31.181' or data.get('body') != 17:
                                raise ValueError('车辆与航向标定配置不匹配')
                            if (not finite(angle) or abs(angle) > math.pi or state.phase != 'IDLE'
                                    or ready_since is None or now-ready_since < .5
                                    or arm_future is not None or configure_future is not None or stop_future is not None):
                                raise ValueError('航向配置须在车辆停稳、反馈正常时写入')
                            field = self.field_config
                            if not isinstance(field,dict) or field.get('body') != 17:
                                raise ValueError('车端缺少 31181 的场地标定配置')
                            self.calibration = dict(transform=(field['origin'],field['matrix'],field['azimuth']),
                                                    bounds=field['bounds'],heading=angle,body=17)
                        elif op == 'stop':
                            state.stop(now, '你点击了停止，正在确认停稳')
                        elif op in ('move', 'navigate'):
                            if data.get('ticket') != state.move_ticket:
                                raise ValueError('旧动作已失效，请等待状态刷新后重新点击')
                            if health:
                                raise ValueError(health)
                            if ready_since is None or now-ready_since < .5:
                                raise ValueError('请等小车停稳及保护状态恢复')
                            if arm_future is not None or configure_future is not None:
                                raise ValueError('上一条使能请求仍在处理中')
                            if not arm.service_is_ready() or not configure.service_is_ready():
                                raise ValueError('保护使能服务未就绪')
                            navigation = None
                            if op == 'navigate':
                                navigation, calibration = prepared
                                if calibration is not self.calibration:
                                    raise ValueError('航向标定已更新，请重新开始到点')
                                if now-navigation.pose[1] >= POSE_AGE:
                                    raise ValueError('路径检查完成时起点位姿已过期，请重新开始到点')
                                navigation.wait_until = now+.65
                                cmd, duration = (0., 0.), navigation.duration
                            else:
                                cmd, duration = validate_move(data)
                            state.begin(now, cmd, duration, navigation)
                            guard_stop = None
                            if op == 'move':
                                jog_odom = dict(action_id=state.action_id, direction=data.get('direction'),
                                                positive=0, negative=0, lateral_max=0., yaw_max=0.)
                                last_jog_odom_at = None
                            result['action_id'] = state.action_id
                            arm_action = state.action_id
                            request = SetParameters.Request()
                            request.parameters = [Parameter(name='max_active_seconds', value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=duration+1.))]
                            configure_future = configure.call_async(request)
                        elif op == 'reset':
                            if state.estop_latched:
                                state.reset_emergency(now, low and disarmed and not health and arm_future is None and configure_future is None)
                            else:
                                state.stop(now, '重新检查连接，先确认停稳')
                        else:
                            raise ValueError('未知请求')
                    except (ValueError, RuntimeError) as exc:
                        result = {'ok': False, 'error': str(exc)}
                    reply.put_nowait(result)

                if health and state.phase in ('ARMING', 'MOVING'):
                    if not guard_fresh:
                        guard_age = round((now-guard[1])*1000) if guard[0] else None
                        guard_stop = dict(action_id=state.action_id,phase=state.phase,age_ms=guard_age)
                        print(f'GUARD_FEEDBACK_EXPIRED action={state.action_id} phase={state.phase} '
                              f'age_ms={guard_age}',flush=True)
                    state.stop(now, health+'，已请求停车')
                if configure_future is not None and configure_future.done():
                    try:
                        result = configure_future.result()
                        valid = result and len(result.results) == 1 and result.results[0].successful
                        if valid and state.phase == 'ARMING' and arm_action == state.action_id and state.lease_fresh(now) and now < state.deadline and not state.estop_latched:
                            arm_future = arm.call_async(Trigger.Request())
                        else:
                            state.stop(now, '保护计时配置未通过或动作已取消')
                    except Exception:
                        state.stop(now, '保护计时配置错误，已请求停车')
                    configure_future = None
                if arm_future is not None and arm_future.done():
                    try:
                        res = arm_future.result()
                        if state.phase == 'ARMING' and arm_action == state.action_id and res and res.success:
                            if not state.armed(now):
                                state.stop(now, '使能响应过期，已请求停车')
                        else:
                            state.stop(now, '使能未通过或动作已取消，已请求停车')
                    except Exception:
                        state.stop(now, '使能服务错误，已请求停车')
                    arm_future = None
                vx, wz = state.output(now, low)
                if state.phase == 'MOVING' and now-(state.deadline-state.duration) > .12 and guard_fresh and guard[0].get('state') != 'ARMED':
                    state.stop(now, '保护已锁定：'+str(guard[0].get('reason', 'unknown')))
                    vx, wz = 0., 0.
                # Only publish while executing/stopping. No background user input to arm.
                if state.phase in ('MOVING', 'STOPPING', 'FAULT'):
                    msg = Twist()
                    msg.linear.x, msg.angular.z = vx, wz
                    pub.publish(msg)
                if stop_future is not None and stop_future.done():
                    stop_future = None
                if state.phase in ('STOPPING', 'FAULT'):
                    if stop_future is None and now-last_stop_call > .20 and stop.service_is_ready():
                        stop_future = stop.call_async(Trigger.Request())
                        last_stop_call = now
                # No IDLE while an outstanding arm request might still arrive.
                state.settle(now, low, disarmed and arm_future is None and configure_future is None and stop_future is None)
                if state.phase == 'IDLE' and guard_fresh and not disarmed:
                    state.stop(now, '检测到非预期使能，已请求停车')
                can_move = (state.phase == 'IDLE' and not health and ready_since is not None
                            and now-ready_since >= .5 and state.lease_fresh(now) and arm_future is None and configure_future is None and stop_future is None and not state.estop_latched)
                if (jog_odom and jog_odom['action_id'] == state.action_id
                        and state.phase == 'MOVING' and odom_fresh and odom[1] != last_jog_odom_at):
                    last_jog_odom_at = odom[1]
                    vx, vy, wz = odom[0]
                    jog_odom['positive'] += int(vx >= .035)
                    jog_odom['negative'] += int(vx <= -.035)
                    jog_odom['lateral_max'] = max(jog_odom['lateral_max'],abs(vy))
                    jog_odom['yaw_max'] = max(jog_odom['yaw_max'],abs(wz))
                snapshot = dict(ready=bool(can_move), phase=state.phase, reason=state.reason,
                                health=health, moving=state.phase in ('ARMING', 'MOVING'),
                                odom_fresh=bool(odom_fresh), guard_fresh=bool(guard_fresh),
                                guard_status_age_ms=round((now-guard[1])*1000) if guard[0] else None,
                                guard_status_transport='local_socket',
                                last_guard_stop=guard_stop,
                                velocity=list(odom[0]) if odom_fresh else None,
                                guard=guard[0] if guard_fresh else None,
                                remaining=max(0., state.deadline-now) if state.phase == 'MOVING' else 0.,
                                duration=state.duration, max_speed=MAX_LINEAR_SPEED, estop_latched=state.estop_latched,
                                panel_version=4,
                                navigation_available=self.calibration is not None,
                                navigation_max_speed=MAX_LINEAR_SPEED,
                                navigation_preflight=True,
                                navigation_jes_trial=True,
                                navigation_in_place=True,
                                navigation_peer_clearance_m=MIN_PEER_SEPARATION,
                                heading_offset_rad=self.calibration['heading'] if self.calibration else None,
                                navigation_clock=now,
                                navigation=state.navigation.status(now) if state.navigation else None,
                                action_id=state.action_id, robot=ROBOT_IP,
                                jog_odometry=jog_odom.copy() if jog_odom else None,
                                ticket=state.move_ticket,
                                lease_fresh=state.lease_fresh(now),
                                heartbeat_age_ms=None if state.heartbeat_at is None else
                                round((now-state.heartbeat_at)*1000))
                with self.lock:
                    self.snapshot = snapshot
                self.started.set()
                # Bound abandoned backend lifetime. The separate guard stays zero/latched.
                if now-self.last_http > 60.:
                    print('EXIT idle_http_60s: no authenticated status or commands; independent guard remains stopped', flush=True)
                    break
                time.sleep(.025)
        except BaseException as exc:
            self.error = str(exc)
            print('EXIT controller_error: '+type(exc).__name__+': '+str(exc), flush=True)
            with self.lock:
                self.snapshot = dict(ready=False, phase='FAULT', reason=str(exc), moving=False)
            self.started.set()
        finally:
            if guard_socket is not None:
                guard_socket.close()
            if socket_bound:
                guard_socket_path.unlink(missing_ok=True)
            if node is not None:
                try:
                    if pub is not None:
                        for _ in range(20):
                            pub.publish(Twist())
                            time.sleep(.05)
                    # The independent guard times out, latches, and keeps sending zero.
                    node.destroy_node()
                    rclpy.shutdown()
                except Exception:
                    pass
            if guard_log is not None:
                guard_log.close()
            self.quit.set()


class Handler(BaseHTTPRequestHandler):
    server_version = 'R550Panel/1'
    # Browser reuses connections instead of opening an SSH channel per request.
    # Every normal response below has Content-Length; invalid POSTs close.
    protocol_version = 'HTTP/1.1'

    def setup(self):
        super().setup()
        self.connection.settimeout(5.)
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def handle(self):
        try:
            super().handle()
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, TimeoutError):
            # Browser cancellations are expected on a lossy link. They must not
            # flood the SSH stdout channel with tracebacks or replay a request.
            self.close_connection = True
    def log_message(self, *args):
        pass  # Never log authentication material or URL fragments.

    def send_json(self, code, body):
        raw = json.dumps(body, ensure_ascii=False, allow_nan=False).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(raw)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        if self.close_connection:
            self.send_header('Connection', 'close')
        self.end_headers()
        self.wfile.write(raw)

    def valid_host(self):
        return self.headers.get('Host', '') in PANEL_HOSTS

    def authorized(self):
        expected = 'Bearer '+self.server.token
        supplied = self.headers.get('Authorization', '')
        return self.valid_host() and hmac.compare_digest(supplied.encode(), expected.encode())

    def do_GET(self):
        if not self.valid_host():
            return self.send_json(403, {'error': '仅接受本机 SSH 隧道'})
        if self.path in ('/', '/index.html', '/embedded'):
            embedded = self.path == '/embedded'
            html = (self.server.folder/'panel.html').read_text(encoding='utf-8')
            html = html.replace('__R550_ROBOT_IP__', ROBOT_IP)
            if embedded:
                html = html.replace('</head>', '<style>'+(self.server.folder/'embedded_panel.css').read_text(encoding='utf-8')+'</style></head>')
                bridge = (self.server.folder/'embedded_panel.js').read_text(encoding='utf-8')
                bridge = bridge.replace(
                    "new Set([centerOrigin,'http://localhost:18879'])",
                    'new Set('+json.dumps(CENTER_ORIGINS)+')',
                )
                html = html.replace('speedUpdate();gate();poll();', bridge+'\nspeedUpdate();gate();poll();')
            raw = html.encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(raw)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Referrer-Policy', 'no-referrer')
            if not embedded:
                self.send_header('X-Frame-Options', 'DENY')
            ancestors = ' '.join(CENTER_ORIGINS) if embedded else "'none'"
            self.send_header('Content-Security-Policy', "default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self'; frame-ancestors "+ancestors+"; base-uri 'none'; form-action 'none'")
            self.end_headers()
            self.wfile.write(raw)
            return
        if self.path == '/api/status':
            if not self.authorized():
                return self.send_json(403, {'error': '请使用启动器打开面板'})
            self.server.controller.last_http = time.monotonic()
            if self.headers.get('X-R550-Renew-Lease') == 'active':
                heartbeat = self.server.controller.request('heartbeat', {})
                if not heartbeat.get('ok'):
                    return self.send_json(503, heartbeat)
            status = self.server.controller.status()
            if self.headers.get('X-R550-Navigation-Status') == 'compact':
                status = {name: status[name] for name in NAV_STATUS_FIELDS if name in status}
                status['navigation_clock'] = time.monotonic()
            return self.send_json(200, status)
        self.send_json(404, {'error': 'not found'})

    def stream_navigation(self):
        if (self.headers.get('Upgrade') != 'r550-mocap' or
                self.headers.get('Content-Length') != '0'):
            return self.send_json(400, {'error': '位姿流握手无效'})
        self.connection.settimeout(.48)
        self.send_response(101)
        self.send_header('Connection', 'Upgrade')
        self.send_header('Upgrade', 'r550-mocap')
        self.end_headers()
        self.wfile.flush()
        while True:
            raw = self.rfile.readline(769)
            if not raw or not raw.endswith(b'\n') or len(raw) > 768:
                return
            try:
                data = json.loads(raw)
                if not isinstance(data,dict) or type(data.get('action')) is not int:
                    return
                self.server.controller.last_http = time.monotonic()
                result = self.server.controller.request('nav-pose', data)
            except (ValueError, queue.Full):
                return
            if not result.get('relay_active'):
                return

    def do_POST(self):
        # Before validation, some rejected requests have an unread body. Never
        # interpret that body as the next request on a persistent connection.
        self.close_connection = True
        if not self.authorized():
            return self.send_json(403, {'error': '未授权'})
        origin = self.headers.get('Origin')
        if origin is not None and origin not in PANEL_ORIGINS:
            return self.send_json(403, {'error': '来源校验失败'})
        if self.path == '/api/nav-stream':
            if origin is None:
                return self.send_json(403, {'error':'位姿流来源无效'})
            return self.stream_navigation()
        if self.headers.get('Content-Type', '').split(';')[0] != 'application/json':
            return self.send_json(415, {'error': '只接受 JSON'})
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if not 0 < size <= 1024:
                raise ValueError('请求长度无效')
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError('请求格式无效')
            op = self.path.removeprefix('/api/')
            if self.path not in ('/api/move', '/api/navigate', '/api/nav-prepare', '/api/nav-pose',
                                 '/api/stop', '/api/estop', '/api/heartbeat', '/api/reset', '/api/configure-heading'):
                return self.send_json(404, {'error': 'not found'})
            self.close_connection = (self.request_version != 'HTTP/1.1'
                                     or self.headers.get('Connection', '').lower() == 'close')
            self.server.controller.last_http = time.monotonic()
            if op == 'nav-prepare' and origin is None:
                return self.send_json(403, {'error': '规划请求来源无效'})
            if op == 'nav-pose' and (origin is None or type(data.get('action')) is not int):
                return self.send_json(400, {'error': '位姿来源或动作编号无效'})
            result = self.server.controller.request(op, data)
            if op in ('nav-prepare', 'navigate', 'nav-pose'):
                result['navigation_clock'] = time.monotonic()
            self.send_json(200 if result.get('ok') else 409, result)
        except (ValueError, queue.Full) as exc:
            self.send_json(400, {'error': str(exc)})


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--token-file', required=True)
    args = parser.parse_args()
    folder = Path(__file__).resolve().parent
    token = Path(args.token_file).read_text().strip()
    if len(token) < 32:
        raise ValueError('Invalid token')
    # Bind before touching ROS, so a second launch cannot affect the existing session.
    server = ThreadingHTTPServer(('127.0.0.1', PANEL_PORT), Handler)
    server.daemon_threads = True
    server.token, server.folder = token, folder
    controller = Controller(folder)
    server.controller = controller
    def shutdown(signum, frame):
        controller.quit.set()
    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    controller.started.wait(60.)
    if controller.error or not controller.started.is_set():
        print('ERROR '+str(controller.error or 'ROS startup timed out'), flush=True)
        controller.quit.set()
        controller.thread.join(timeout=3)
        server.server_close()
        return 1
    print('READY', flush=True)
    server.timeout = .2
    try:
        while not controller.quit.is_set():
            server.handle_request()
    finally:
        controller.quit.set()
        controller.thread.join(timeout=3)
        server.server_close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
