"""Forward only current XingYing frames to an explicitly started navigation."""
import http.client
import json
import math
import socket
from threading import BrokenBarrierError
import time
from urllib.parse import urlsplit


class NavigationLinkError(OSError):
    pass


class RepeatedFrame(ValueError):
    pass


def request(client, path, headers=None, data=None, failure=None):
    try:
        client.request('GET' if data is None else 'POST', path, headers=headers or {},
                       body=None if data is None else json.dumps(data))
        with client.getresponse() as response:
            result = json.loads(response.read())
            if response.status != 200 or result.get('ok') is False:
                raise ValueError(result.get('error') or '车端请求未通过')
            return result
    except (OSError,http.client.HTTPException) as exc:
        if failure is None:
            raise
        raise NavigationLinkError(failure) from exc


class NavigationRelay:
    def __init__(self, backend, session, body_name, closing, peer_bodies=(), field_transform=None):
        target = urlsplit(backend)
        self.vehicle = http.client.HTTPConnection(target.hostname, target.port, timeout=.31)
        self.mocap = http.client.HTTPConnection('127.0.0.1', 18877, timeout=.15)
        self.body = session['rigid_body_id']
        self.body_name = body_name
        self.headers = {'Authorization': 'Bearer '+session['token'],
                        'Origin': backend, 'Content-Type': 'application/json'}
        self.closing = closing
        self.peer_bodies = tuple(peer_bodies)
        self.field_transform = field_transform
        self.clock_samples = []
        self.frame_sent = -1

    def observe_clock(self, vehicle_clock):
        received = time.monotonic()
        self.clock_samples = [(t,v) for t,v in self.clock_samples if received-t <= 3.]
        self.clock_samples.append((received,vehicle_clock))

    def set_vehicle_timeout(self, timeout):
        self.vehicle.timeout = timeout
        if self.vehicle.sock is not None:
            self.vehicle.sock.settimeout(timeout)

    def read_status(self, stage):
        headers = {**self.headers,'X-R550-Navigation-Status':'compact'}
        started = time.monotonic()
        for timeout in (.31,.60):
            self.set_vehicle_timeout(timeout)
            try:
                status = request(self.vehicle,'/api/status',headers)
                if 'navigation_clock' in status:
                    self.observe_clock(status['navigation_clock'])
                return status
            except (OSError,http.client.HTTPException):
                self.vehicle.close()
        elapsed = round((time.monotonic()-started)*1000)
        raise NavigationLinkError(f'{stage}失败（含一次重试，共 {elapsed} ms），车辆未启动')

    def sample(self, report_failure=False):
        started = time.monotonic()
        payload = request(self.mocap, '/api/status',
                          failure='动捕接收器应答超时，车辆未启动' if report_failure else None)
        if not payload.get('fresh') or type(payload.get('frame_number')) is not int:
            raise ValueError('没有新鲜的动捕数据')
        frame = payload['frame_number']
        body = next((b for b in payload['rigid_bodies'] if b['id']==self.body
                     and b['name']==self.body_name and b.get('fresh_pose_valid')), None)
        now = time.monotonic()
        # Vehicle timestamps predate their local receipt. A small allowance
        # for oscillator drift keeps the extrapolated send time conservative.
        lower = [v+now-t-.001*(now-t) for t,v in self.clock_samples if now-t<=100.]
        age = payload['frame_age_seconds']+now-started
        if not body or not lower or not 0 <= age <= .22:
            raise ValueError('没有新鲜的车辆位姿')
        if frame <= self.frame_sent:
            raise RepeatedFrame('动捕帧未更新')
        peers = []
        origin,matrix = self.field_transform if self.peer_bodies else (None,None)
        for peer_id,peer_name in self.peer_bodies:
            peer = next((item for item in payload['rigid_bodies']
                         if item['id']==peer_id and item['name']==peer_name),None)
            valid = bool(peer and peer.get('fresh_pose_valid') and
                         isinstance(peer.get('position_m'),list) and len(peer['position_m'])>=2)
            if valid:
                dx,dy = peer['position_m'][0]-origin[0],peer['position_m'][1]-origin[1]
                xy = [matrix[0][0]*dx+matrix[0][1]*dy,
                      matrix[1][0]*dx+matrix[1][1]*dy]
                valid = all(math.isfinite(value) for value in xy)
            else:
                xy = None
            peers.append(dict(id=peer_id,name=peer_name,valid=valid,xy=xy))
        return dict(body=self.body, frame=frame, position=body['position_m'],
                    quaternion=body['quaternion_xyzw'], age=age, clock=max(lower)-.005,
                    peers=peers)

    def start(self, data, barrier=None, apply_heading=None):
        current = self.read_status('启动前车端状态查询')
        if apply_heading is not None and apply_heading(current):
            current = self.read_status('航向更新后的车端状态查询')
        if not current.get('ready') or not current.get('navigation_available'):
            raise ValueError('车端未就绪。车辆须停稳，控制页面须保持在前台。')
        options = {}
        if data.get('rotate_only') is True:
            if not current.get('navigation_in_place') or not current.get('navigation_preflight'):
                raise ValueError('车端需要重新连接以加载原地转向')
            options['rotate_only'] = True
        if data.get('jes_trial') is True:
            if not current.get('navigation_jes_trial') or not current.get('navigation_preflight'):
                raise ValueError('车端需要重新连接以加载 JES 赛道限制')
            options['jes_trial'] = True
        if 'speed' in data:
            speed = data['speed']
            if type(speed) not in (float, int) or not .20 <= speed <= 1.:
                raise ValueError('到点移速须在 0.20～1.00 m/s 之间')
            if speed > current.get('navigation_max_speed', .50):
                raise ValueError('车端仍使用旧速度上限，请重新连接该车辆')
            options['speed'] = speed
        sample = self.sample(report_failure=True)
        command = dict(target=data.get('target'),heading_deg=data.get('heading_deg'),
                       supervised=data.get('supervised'),ticket=current['ticket'],pose=sample,
                       peers=sample['peers'],**options)
        if current.get('navigation_preflight'):
            self.set_vehicle_timeout(2.9)
            plan = request(self.vehicle,'/api/nav-prepare',self.headers,command,
                           failure='路线规划应答超时，车辆未启动')
            if 'navigation_clock' in plan:
                self.observe_clock(plan['navigation_clock'])
            if barrier is not None:
                try:
                    barrier.wait()
                except BrokenBarrierError as exc:
                    raise ValueError('双车预规划未同时完成或已取消，本车未启动') from exc
            if barrier is not None or 'navigation_clock' not in plan:
                refreshed = self.read_status('规划后车端状态复核')
                ticket = refreshed.get('ticket') if refreshed.get('ready') else None
            else:
                # The vehicle rechecks readiness and consumes the ticket on submit.
                ticket = plan.get('ticket')
            if ticket != current['ticket']:
                raise ValueError('规划完成时车端已变为未就绪，请重新开始到点')
            self.frame_sent = sample['frame']
            try:
                sample = self.sample(report_failure=True)
            except RepeatedFrame:
                time.sleep(.018)
                sample = self.sample(report_failure=True)
            command = dict(plan_id=plan['plan_id'],ticket=ticket,pose=sample,
                           peers=sample['peers'])
        if barrier is not None:
            try:
                barrier.wait()
            except BrokenBarrierError as exc:
                raise ValueError('双车启动复核未同时完成或已取消，本车未启动') from exc
        if self.closing.is_set():
            raise ValueError('动捕控制中心正在关闭，车辆未启动')
        self.set_vehicle_timeout(.55)
        result = request(self.vehicle, '/api/navigate', self.headers,
                         command,failure='车端启动回执超时，请确认停车后重试')
        self.set_vehicle_timeout(.31)
        self.observe_clock(result['navigation_clock'])
        self.frame_sent = sample['frame']
        return result['action_id']

    def follow(self, action_id):
        headers = {**self.headers, 'Connection':'Upgrade', 'Upgrade':'r550-mocap'}
        expires = time.monotonic()+98.
        reconnect_until = None
        while not self.closing.is_set() and time.monotonic() < expires:
            now = time.monotonic()
            if reconnect_until is not None and now >= reconnect_until:
                return
            try:
                if reconnect_until is not None:
                    self.set_vehicle_timeout(min(.12,reconnect_until-now))
                    status = request(self.vehicle,'/api/status',
                                     {**self.headers,'X-R550-Navigation-Status':'compact'})
                    if (status.get('action_id') != action_id
                            or status.get('phase') not in ('ARMING','MOVING','STOPPING')):
                        return
                    now = time.monotonic()
                    if now >= reconnect_until:
                        return
                timeout = .31 if reconnect_until is None else min(.20,reconnect_until-now)
                self.set_vehicle_timeout(timeout)
                self.vehicle.request('POST','/api/nav-stream',body=b'',headers=headers)
                with self.vehicle.getresponse() as response:
                    if response.status != 101 or response.getheader('Upgrade') != 'r550-mocap':
                        return
                    response.read()
                channel = self.vehicle.sock
                channel.settimeout(.14)
                channel.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
                while not self.closing.is_set() and time.monotonic() < expires:
                    started = time.monotonic()
                    if reconnect_until is not None and started >= reconnect_until:
                        return
                    try:
                        sample = self.sample()
                    except RepeatedFrame:
                        pass
                    except (OSError, http.client.HTTPException, ValueError):
                        self.mocap.close()
                    else:
                        raw = json.dumps(dict(sample,action=action_id),separators=(',',':')).encode()
                        channel.sendall(raw+b'\n')
                        self.frame_sent = sample['frame']
                        reconnect_until = None
                    self.closing.wait(max(.010,.055-(time.monotonic()-started)))
            except ValueError:
                return
            except (OSError, http.client.HTTPException):
                self.vehicle.close()
                if reconnect_until is None:
                    reconnect_until = time.monotonic()+.34
                self.closing.wait(.020)

    def close(self):
        self.vehicle.close()
        self.mocap.close()
