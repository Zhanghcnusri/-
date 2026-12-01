"""Local mocap workspace with an authenticated, subordinate driving panel."""
from __future__ import annotations
import hmac
import http.client
import json
import os
from pathlib import Path
import subprocess
import secrets
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import urllib.error
import urllib.request
from urllib.parse import parse_qs, urlsplit
import webbrowser

ROOT = Path(__file__).resolve().parent
OUTPUTS = ROOT.parent
REFEREE_ROOT = Path(r'C:\Users\lenovo\Desktop\3v3_gazebo_demo\1v1_gazebo')
CAR_ROOT = OUTPUTS/'R550_点击控制'
MOCAP_ROOT = OUTPUTS/'XingYing_动捕接收'
sys.path.insert(0, str(CAR_ROOT))
sys.path.insert(0, str(ROOT))
B1 = __name__ == '__main__' and '--b1' in sys.argv
if B1:
    os.environ.update(R550_PANEL_PORT='18881', R550_CENTER_PORT='18882',
                      R550_ROS_DOMAIN='5', R550_LOCAL_ROS='1')
from launch_panel import App, CENTER_PORT, PORT as PANEL_PORT, connection_log
from windows_credentials import credential_path, load_password
from shared_session import read_session
from navigation_relay import NavigationLinkError, NavigationRelay
import fleet
import heading_calibration
import jes_course
import jes_match

PORT = CENTER_PORT
NO_PROXY = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def request_local(url, data=None, headers=None, timeout=2):
    req = urllib.request.Request(url, data=data, headers=headers or {})
    return NO_PROXY.open(req, timeout=timeout)


def load_registry():
    registry = json.loads((ROOT/'vehicles.json').read_text(encoding='utf-8-sig'))
    ids, bodies, slots = set(), set(), set()
    for v in registry['vehicles']:
        body = v['rigid_body_id']
        if body is None and v.get('control_enabled'):
            raise ValueError('未绑定刚体的车辆不能启用控制')
        if v['id'] in ids or (body is not None and body in bodies) or (v['team'], v['slot']) in slots:
            raise ValueError('车辆 ID、刚体 ID、队伍位置不能重复')
        if v['team'] not in ('A', 'B') or not 1 <= v['slot'] <= 5:
            raise ValueError('队伍必须是 A/B，位置必须为 1–5')
        ids.add(v['id'])
        slots.add((v['team'], v['slot']))
        if body is not None:
            bodies.add(body)
    if sum(bool(v.get('control_enabled')) for v in registry['vehicles']) > 1:
        raise ValueError('当前启动器只能为一台登记小车建立控制连接')
    return registry


def ensure_receiver():
    try:
        with request_local('http://127.0.0.1:18877/api/status') as r:
            s = json.load(r)
        if 'rigid_bodies' not in s:
            raise RuntimeError('18877 已被其他服务占用')
        config = json.loads((MOCAP_ROOT/'config.json').read_text(encoding='utf-8-sig'))
        if any(s.get(key) != config[key] for key in ('server_ip', 'selected_body_id', 'selected_body_name')):
            raise RuntimeError('运行中的动捕接收器使用旧配置，请关闭该接收窗口后重新启动。')
        return False
    except (urllib.error.URLError, TimeoutError):
        pass
    subprocess.Popen([sys.executable, '-u', str(MOCAP_ROOT/'receiver.py'), '--no-browser'],
                     cwd=str(MOCAP_ROOT), creationflags=getattr(subprocess, 'CREATE_NEW_CONSOLE', 0))
    return True


class Center:
    def __init__(self, app=None, port=PORT, backend_url=f'http://127.0.0.1:{PANEL_PORT}', reuse_sessions=False):
        self.app = app
        self.port = port
        self.backend_url = backend_url
        self.registry = load_registry()
        if B1:
            self.control_vehicle = next(v.copy() for v in self.registry['vehicles'] if v['id'] == 'r550_31181')
        else:
            self.control_vehicle = next((v.copy() for v in self.registry['vehicles'] if v.get('control_enabled')), None)
        self.httpd = None
        self.connect_key = secrets.token_urlsafe(32)
        self.reuse_sessions = reuse_sessions
        self.navigation_lock = threading.Lock()
        self.navigation_owners = {}
        self.jes_barriers = {}
        self.jes_leases = {vehicle_id:fleet.LeaseConnection(origin)
                           for vehicle_id,origin in fleet.PANEL_ORIGINS.items()}
        self.calibration_lock = threading.Lock()
        self.calibration_ready = False
        self.field_config = json.loads((CAR_ROOT/'field_navigation.json').read_text(encoding='utf-8'))
        self.navigation_closing = threading.Event()

    def session(self):
        app = self.app
        token = getattr(app, 'token', None)
        client = getattr(app, 'client', None)
        transport = client.get_transport() if client else None
        connected = bool(app and app.connected and token and transport and transport.is_active())
        vehicle = self.control_vehicle
        shared = None
        if vehicle and self.reuse_sessions and not connected:
            shared = read_session(vehicle['robot_ip'], vehicle['username'])
        external = bool(shared and shared['pid'] != os.getpid())
        if external:
            token, connected = shared['token'], True
        connected_host = shared['host'] if external else getattr(app, 'connected_host', '')
        connected_user = shared['username'] if external else getattr(app, 'connected_user', '')
        supported = bool(vehicle and vehicle in self.registry['vehicles']
                         and connected_host == vehicle['robot_ip'] and connected_user == vehicle['username'])
        return {'connected': connected and supported,
                'vehicle_id': vehicle['id'] if vehicle else None,
                'rigid_body_id': vehicle['rigid_body_id'] if vehicle else None,
                'token': token if connected and supported else None,
                'registry': self.registry,
                'connect_key': self.connect_key,
                'direct_control_url': self.backend_url+'/embedded',
                'external_connection': external and supported,
                'connecting': bool(getattr(app, 'working', False)),
                'connection_message': '复用独立驾驶台的车辆连接' if external else getattr(app, 'connection_message', '等待车辆连接'),
                'control_scope': f"当前绑定 {vehicle['id']}" if vehicle else '当前未配置控制车辆'}

    def claim_navigation(self, vehicle_id, match_round=None):
        with self.navigation_lock:
            if self.navigation_owners and (match_round is None or vehicle_id in self.navigation_owners
                    or any(owner != match_round for owner in self.navigation_owners.values())):
                raise ValueError('上一条到点或标定任务正在执行或停车')
            self.navigation_owners[vehicle_id] = match_round
            if match_round is not None:
                if match_round not in self.jes_barriers:
                    self.jes_barriers[match_round] = threading.Barrier(2,timeout=3.5)
                return self.jes_barriers[match_round]

    def release_navigation(self, vehicle_id):
        with self.navigation_lock:
            match_round = self.navigation_owners.pop(vehicle_id)
            if match_round is not None and match_round not in self.navigation_owners.values():
                del self.jes_barriers[match_round]

    def cancel_jes_preflight(self, vehicle_id):
        with self.navigation_lock:
            barrier = self.jes_barriers.get(self.navigation_owners.get(vehicle_id))
            if barrier is not None:
                barrier.abort()

    def start_navigation(self, session, data, match_round=None):
        vehicle_id = session['vehicle_id']
        vehicle = next((v for v in self.registry['vehicles'] if v['id'] == vehicle_id
                        and v['rigid_body_id'] == session['rigid_body_id']), None)
        if not vehicle or vehicle_id not in fleet.PANEL_ORIGINS:
            raise ValueError('车辆与动捕刚体绑定不匹配')
        if not isinstance(data, dict) or data.get('supervised') is not True:
            raise ValueError('须确认现场准备')
        backend = fleet.PANEL_ORIGINS[vehicle_id]
        peer_bodies = [(item['rigid_body_id'],item['rigid_body_name'])
                       for item in self.registry['vehicles']
                       if item['id'] in fleet.PANEL_ORIGINS and item['id'] != vehicle_id]
        field_transform = (self.field_config['origin'],self.field_config['matrix'])
        barrier = self.claim_navigation(vehicle_id,match_round)
        relay = None
        try:
            relay = NavigationRelay(backend, session, vehicle['rigid_body_name'],
                                    self.navigation_closing,peer_bodies,field_transform)
            if vehicle_id != fleet.B1_ID:
                action = relay.start(data,barrier)
            else:
                if not self.calibration_lock.acquire(blocking=False):
                    raise ValueError('31181 正在采集航向，请稍后再开始到点')
                try:
                    angle = heading_calibration.read_b1_heading()
                    if angle is None:
                        raise ValueError('请先完成 31181 前进与后退航向标定')
                    action = relay.start(data,barrier,
                                         lambda status: self.apply_b1_heading(session,angle,status))
                finally:
                    self.calibration_lock.release()
            threading.Thread(target=self._follow_navigation, args=(relay,action,vehicle_id), daemon=True).start()
        except BaseException:
            if barrier is not None:
                barrier.abort()
            if relay is not None:
                relay.close()
            self.release_navigation(vehicle_id)
            raise
        return action

    def apply_b1_heading(self, session, angle, status=None):
        origin = fleet.PANEL_ORIGINS[fleet.B1_ID]
        headers = {'Authorization': 'Bearer '+session['token'], 'Origin': origin,
                   'Content-Type': 'application/json'}
        if status is None:
            status = heading_calibration.read_sample(request_local,origin+'/api/status',headers)
        if status.get('robot') != heading_calibration.B1_IP:
            raise ValueError('31181 里程计来源不匹配')
        if status.get('heading_offset_rad') == angle:
            return False
        raw = json.dumps({'heading':angle,'body':heading_calibration.B1_BODY}).encode()
        try:
            with request_local(origin+'/api/configure-heading', data=raw, headers=headers, timeout=1.8) as reply:
                result = json.load(reply)
        except urllib.error.HTTPError as exc:
            raise ValueError(json.load(exc).get('error','车端航向配置未获确认')) from exc
        if not result.get('ok'):
            raise ValueError('车端航向配置未获确认')
        return True

    def capture_b1_heading(self, session, data):
        if not self.calibration_lock.acquire(blocking=False):
            raise ValueError('已在采集 31181 航向')
        try:
            self.claim_navigation(fleet.B1_ID)
        except ValueError:
            self.calibration_lock.release()
            raise
        try:
            origin = fleet.PANEL_ORIGINS[fleet.B1_ID]
            headers = {'Authorization':'Bearer '+session['token']}
            direction = data.get('direction')
            track = heading_calibration.capture(request_local,origin+'/api/status',headers,direction,
                                                lambda value: setattr(self, 'calibration_ready', value))
            record = heading_calibration.combine(heading_calibration.read_b1_record(),direction,track)
            if 'heading' in record:
                self.apply_b1_heading(session,record['heading'])
            heading_calibration.store(record)
            return record
        finally:
            self.calibration_ready = False
            self.release_navigation(fleet.B1_ID)
            self.calibration_lock.release()

    def _follow_navigation(self, relay, action, vehicle_id):
        try:
            relay.follow(action)
        finally:
            relay.close()
            self.release_navigation(vehicle_id)

    def serve(self):
        center = self
        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                pass

            def check_request(self):
                hosts = {f'127.0.0.1:{center.port}', f'localhost:{center.port}'}
                origin = self.headers.get('Origin')
                if self.headers.get('Host') not in hosts or (origin and origin not in {'http://'+h for h in hosts}):
                    self.send_error(403)
                    return False
                if self.command == 'POST' and origin not in {'http://'+h for h in hosts}:
                    self.send_error(403)
                    return False
                return True

            def reply(self, data, content_type='application/json; charset=utf-8', status=200):
                if not isinstance(data, bytes):
                    data = json.dumps(data, ensure_ascii=False).encode('utf-8')
                self.send_response(status)
                self.send_header('Content-Type', content_type)
                self.send_header('Content-Length', str(len(data)))
                self.send_header('Cache-Control', 'no-store')
                self.send_header('X-Content-Type-Options', 'nosniff')
                self.send_header('Referrer-Policy', 'no-referrer')
                self.send_header('Content-Security-Policy', "frame-ancestors 'self'")
                self.end_headers()
                try:
                    self.wfile.write(data)
                except (BrokenPipeError, ConnectionAbortedError, ConnectionResetError):
                    pass  # The browser can cancel a timed out request.

            def proxy(self, target, body=None, auth=None):
                headers = {'Content-Type': 'application/json'}
                if auth:
                    headers['Authorization'] = auth
                    headers['Origin'] = center.backend_url
                try:
                    with request_local(target, data=body, headers=headers, timeout=3) as r:
                        self.reply(r.read(), r.headers.get('Content-Type', 'application/json'))
                except urllib.error.HTTPError as e:
                    self.reply(e.read(), 'application/json', e.code)
                except (OSError, urllib.error.URLError) as e:
                    reason = getattr(e, 'reason', e)
                    if isinstance(reason, (TimeoutError, socket.timeout)):
                        message = '车辆状态/指令响应超时：SSH 隧道未在 3 秒内返回，当前通信不稳定。'
                    else:
                        message = '车辆控制通道暂不可用：'+center.session()['connection_message']
                    connection_log('proxy_failed', error_type=type(reason).__name__)
                    self.reply({'error': message}, status=503)

            def do_GET(self):
                if not self.check_request(): return
                path = urlsplit(self.path).path
                if path == '/view-switch.css' and not B1:
                    self.reply((ROOT/'view_switch.css').read_bytes(), 'text/css; charset=utf-8')
                elif path in ('/', '/mocap/', '/dual', '/dual/'):
                    if B1:
                        self.send_response(302)
                        self.send_header('Location', 'http://127.0.0.1:18879/')
                        self.send_header('Content-Length', '0')
                        self.end_headers()
                    else:
                        view = 'dual_dashboard.html' if path in ('/dual', '/dual/') else 'dashboard.html'
                        self.reply((ROOT/view).read_bytes(), 'text/html; charset=utf-8')
                elif path in ('/referee', '/referee/'):
                    self.reply((REFEREE_ROOT/'referee.html').read_bytes(), 'text/html; charset=utf-8')
                elif path in ('/jes', '/jes/') and not B1:
                    self.reply((REFEREE_ROOT/'jes_match.html').read_bytes(), 'text/html; charset=utf-8')
                elif path in ('/api/jes/course', '/api/jes/pair', '/api/jes/duel') and not B1:
                    config = jes_match.course_config(center.field_config,heading_calibration.read_b1_heading())
                    if path == '/api/jes/course':
                        self.reply(config)
                        return
                    try:
                        query = parse_qs(urlsplit(self.path).query,max_num_fields=6)
                        if path == '/api/jes/duel':
                            attacker = int(query.get('attacker', ['13'])[0])
                            if attacker not in jes_course.PEER_BODY:
                                raise ValueError('进攻方车辆无效')
                            raw_zones = query.get('zones', [''])[0]
                            zones = [int(item) for item in raw_zones.split(',') if item != '']
                            count = len(jes_course.DUEL_ZONE_NAMES)
                            if (not 1 <= len(zones) <= count or len(set(zones)) != len(zones)
                                    or any(not 0 <= item < count for item in zones)):
                                raise ValueError('攻防区域编号无效')
                            started = time.monotonic()
                            with request_local('http://127.0.0.1:18877/api/status',timeout=.24) as response:
                                payload = json.load(response)
                            poses = jes_match.read_poses(payload,config,time.monotonic()-started)
                            source = REFEREE_ROOT.parent/'3v3_tactical_upgrade'/'jes_search.py'
                            proposal = jes_match.recommend_duel(attacker,zones,poses,source)
                            self.reply({'mode':'duel','protocol':config['duel_protocol'],
                                        'frame':payload['frame_number'],'proposal':proposal})
                            return
                        available = {}
                        for body in jes_course.LANES:
                            count = len(jes_course.checkpoints(body))
                            points = [int(i) for i in query[str(body)][0].split(',')]
                            if (not 1 <= len(points) <= count or len(set(points)) != len(points)
                                    or any(not 0 <= i < count for i in points)):
                                raise ValueError('检查点编号无效')
                            available[body] = points
                        started = time.monotonic()
                        with request_local('http://127.0.0.1:18877/api/status',timeout=.24) as response:
                            payload = json.load(response)
                        poses = jes_match.read_poses(payload,config,time.monotonic()-started)
                        source = REFEREE_ROOT.parent/'3v3_tactical_upgrade'/'jes_search.py'
                        proposals = {
                            body: jes_match.recommend(body, available[body], poses, source)
                            for body in available
                        }
                        self.reply(dict(proposals=proposals,frame=payload['frame_number']))
                    except (OSError, ImportError):
                        self.reply({'error':'动捕接收器或 JES 搜索源码暂不可用'},status=503)
                    except (KeyError, ValueError):
                        self.reply({'error':'请核对双方动捕、各自赛道位置和剩余检查点'},status=409)
                elif path.startswith('/api/fleet/') and path.endswith('/status') and not B1:
                    parts = path.split('/')
                    if len(parts) != 5:
                        self.send_error(404)
                        return
                    status, payload = fleet.action(center, request_local, parts[3], 'status',
                                                   self.headers.get('Authorization', ''))
                    self.reply(payload, status=status)
                elif path == '/api/heading/31181' and not B1:
                    self.reply(dict(heading_calibration.read_b1_record(), sampling_ready=center.calibration_ready))
                elif path == '/api/fleet' and not B1:
                    self.reply(fleet.snapshot(center, request_local))
                elif path == '/api/session':
                    self.reply(center.session())
                elif path == '/car/':
                    html = (CAR_ROOT/'panel.html').read_text(encoding='utf-8')
                    if center.control_vehicle:
                        html = html.replace('__R550_ROBOT_IP__', center.control_vehicle['robot_ip'])
                    html = html.replace("'/api/", "'/car/api/")
                    html = html.replace('</head>', '<style>'+ (ROOT/'embedded_car.css').read_text(encoding='utf-8')+'</style></head>')
                    bridge = (ROOT/'embedded_car.js').read_text(encoding='utf-8')
                    html = html.replace('speedUpdate();gate();poll();', bridge+'\nspeedUpdate();gate();poll();')
                    self.reply(html.encode('utf-8'), 'text/html; charset=utf-8')
                elif path in ('/car/api/status',):
                    session = center.session()
                    auth = self.headers.get('Authorization', '')
                    if not session['connected'] or not hmac.compare_digest(auth, 'Bearer '+session['token']):
                        self.reply({'error': '车辆连接未就绪'}, status=401); return
                    self.proxy(center.backend_url+'/api/status', auth=auth)
                elif path in ('/api/mocap/status', '/api/mocap/download.csv'):
                    suffix = path.removeprefix('/api/mocap/')
                    self.proxy('http://127.0.0.1:18877/api/'+suffix)
                else:
                    self.send_error(404)

            def do_POST(self):
                if not self.check_request(): return
                path = urlsplit(self.path).path
                if path.startswith('/api/fleet/') and not B1:
                    parts = path.split('/')
                    if len(parts) != 5 or parts[4] not in ('connect', 'stop', 'estop', 'jes-lease'):
                        self.send_error(404)
                        return
                    status, payload = fleet.action(center, request_local, parts[3], parts[4],
                                                   self.headers.get('Authorization', ''))
                    if status == 200 and parts[4] in ('stop','estop'):
                        center.cancel_jes_preflight(parts[3])
                    self.reply(payload, status=status)
                    return
                if path == '/api/connect':
                    if not hmac.compare_digest(self.headers.get('Authorization', ''), 'Bearer '+center.connect_key):
                        self.send_error(401); return
                    if center.app is None:
                        self.reply({'error': '连接窗口尚未启动'}, status=503); return
                    if center.session()['connected']:
                        self.reply({'ok': True, 'message': '已复用现有车辆连接，不重复登录'}); return
                    center.app.events.put(('connect_saved', None))
                    self.reply({'ok': True, 'message': '已请求使用已保存账号连接，不自动运动'})
                    return
                if path in ('/api/navigation/start', '/api/heading/31181', '/api/jes/start'):
                    heading = path == '/api/heading/31181'
                    vehicle_id = fleet.B1_ID if heading else self.headers.get('X-R550-Vehicle', fleet.A1_ID)
                    if vehicle_id not in fleet.PANEL_ORIGINS or B1:
                        self.reply({'error':'车辆请求未识别'}, status=404); return
                    session = center.session() if vehicle_id == fleet.A1_ID else fleet.b1_session(request_local)
                    token = session.get('token')
                    if not session.get('connected') or session.get('vehicle_id') != vehicle_id or not token or not hmac.compare_digest(
                            self.headers.get('Authorization', ''), 'Bearer '+token):
                        self.reply({'error': '车辆会话已变化'}, status=401); return
                    try:
                        size = int(self.headers.get('Content-Length', '0'))
                        if not 0 < size <= 1024:
                            raise ValueError('请求长度无效')
                        data = json.loads(self.rfile.read(size))
                        if not isinstance(data,dict):
                            raise ValueError('请求内容无效')
                        if heading:
                            result = center.capture_b1_heading(session,data)
                            self.reply({'ok':True,'record':result})
                        else:
                            match_round = None
                            if path == '/api/jes/start':
                                points = jes_course.checkpoints(session['rigid_body_id'])
                                checkpoint = data.get('checkpoint')
                                match_round = data.get('round_id')
                                mode = data.get('mode', 'race')
                                role = data.get('role', 'runner')
                                if (data.get('supervised') is not True or type(checkpoint) is not int
                                        or not 0 <= checkpoint < len(points)
                                        or not isinstance(match_round,str) or len(match_round)!=32
                                        or any(c not in '0123456789abcdef' for c in match_round)
                                        or mode not in ('race', 'duel')
                                        or (mode == 'duel' and role not in ('attacker', 'defender'))):
                                    raise ValueError('请确认现场准备并选择有效的 JES 检查点')
                                data = dict(target=list(points[checkpoint]),speed=jes_course.SPEED,
                                            heading_deg=None,supervised=True,jes_trial=True)
                            else:
                                data.pop('jes_trial',None)
                            action = center.start_navigation(session,data,match_round)
                            self.reply({'ok':True,'action_id':action})
                    except NavigationLinkError as exc:
                        self.reply({'error': str(exc)}, status=503)
                    except (OSError, http.client.HTTPException):
                        self.reply({'error': '车辆或动捕未及时响应，请确认停车后重试'}, status=503)
                    except ValueError as exc:
                        self.reply({'error': str(exc)}, status=409)
                    return
                allowed = {'heartbeat', 'move', 'stop', 'estop', 'reset'}
                name = path.removeprefix('/car/api/')
                if not path.startswith('/car/api/') or name not in allowed:
                    self.send_error(404); return
                session = center.session()
                auth = self.headers.get('Authorization', '')
                if not session['connected'] or not hmac.compare_digest(auth, 'Bearer '+session['token']):
                    self.reply({'error': '车辆连接未就绪或会话已更换'}, status=401); return
                try:
                    size = int(self.headers.get('Content-Length', '0'))
                    if not 0 < size <= 4096: raise ValueError()
                    body = self.rfile.read(size)
                    json.loads(body)
                except (ValueError, json.JSONDecodeError):
                    self.send_error(400); return
                self.proxy(center.backend_url+'/api/'+name, body=body, auth=auth)

        class ExclusiveServer(ThreadingHTTPServer):
            allow_reuse_address = os.name != 'nt'
            def server_bind(self):
                if os.name == 'nt':
                    self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
                super().server_bind()
        self.httpd = ExclusiveServer(('127.0.0.1', self.port), Handler)
        self.httpd.daemon_threads = True
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def close(self):
        self.navigation_closing.set()
        with self.navigation_lock:
            for barrier in self.jes_barriers.values():
                barrier.abort()
        if self.httpd:
            self.httpd.shutdown()
            self.httpd.server_close()
        for lease in self.jes_leases.values():
            lease.close()


class IntegratedApp(App):
    def __init__(self, center):
        self.center = center
        self.quiet_errors = True
        self.connected_host = self.connected_user = ''
        super().__init__()
        if center.control_vehicle:
            self.ip.set(center.control_vehicle['robot_ip'])
            self.user.set(center.control_vehicle['username'])
        self.root.title('动捕控制中心 · B1 / 31181 车辆连接' if B1 else '动捕控制中心 · 车辆连接')
        self.status.set('动捕主界面已启动。有保存的账号将自动连接，小车不会自动运动。')
        self.center.app = self
        self.root.after(700, self.auto_connect)

    def auto_connect(self):
        try:
            if self.center.session()['connected']:
                self.status.set('已复用独立驾驶台连接。保持原连接窗口开启即可。')
                self.open_browser()
                return
            if not self.center.control_vehicle:
                return
            if load_password(self.ip.get(), self.user.get()):
                self.connect()
            else:
                self.connection_message = '请输入此小车的 SSH 密码'
                self.status.set(self.connection_message)
                if B1:
                    self.root.deiconify()
                    self.root.lift()
                    self.entries[-1].focus_set()
        except Exception:
            self.connection_message = '已保存密码无法解密，请重新输入密码连接。'
            self.status.set(self.connection_message)

    def connect(self):
        if self.center.session().get('external_connection'):
            self.status.set('复用独立驾驶台的连接；无需重复登录。请保持原连接窗口开启。')
            self.open_browser()
            return
        vehicle = self.center.control_vehicle
        host, username = self.ip.get().strip(), self.user.get().strip()
        if not vehicle or (host, username) != (vehicle['robot_ip'], vehicle['username']):
            self.connection_message = '小车地址或账号与车辆登记不一致，请核对连接窗口。'
            self.status.set(self.connection_message)
            return
        if not self.password.get() and not credential_path(host, username).is_file():
            self.connection_message = '请输入此小车的 SSH 密码'
            self.status.set(self.connection_message)
            self.root.deiconify()
            self.root.lift()
            self.entries[-1].focus_set()
            return
        super().connect()

    def worker(self, host, username, password, remember=False):
        self.connected_host, self.connected_user = host, username
        super().worker(host, username, password, remember)

    def open_browser(self):
        # Main page polls session state, so it need not reload or duplicate a tab.
        if not getattr(self, 'dashboard_opened', False) and '--no-browser' not in sys.argv:
            webbrowser.open(f'http://127.0.0.1:{self.center.port}/')
            self.dashboard_opened = True
        if self.connected:
            self.root.iconify()

    def close(self):
        if self.working:
            super().close()
            return
        super().close()
        self.center.close()


def main():
    ensure_receiver()
    center = Center(reuse_sessions=True)
    try:
        center.serve()
    except OSError:
        webbrowser.open(f'http://127.0.0.1:{PORT}/')
        return
    if not B1:
        fleet.ensure_b1_center(request_local, Path(__file__).resolve())
    app = IntegratedApp(center)
    app.open_browser()
    try:
        app.run()
    finally:
        center.close()


if __name__ == '__main__':
    log_dir = Path(os.environ.get('LOCALAPPDATA', str(ROOT)))/'R550Control'
    log_dir.mkdir(parents=True, exist_ok=True)
    if sys.stdout is None or sys.stderr is None:
        log = (log_dir/'center_startup.log').open('a', encoding='utf-8', buffering=1)
        sys.stdout = sys.stderr = log
    try:
        main()
    except Exception:
        import traceback
        traceback.print_exc()
        raise
