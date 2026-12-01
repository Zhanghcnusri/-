"""Loopback session routing for the two independently owned driving panels."""
import hmac
import heading_calibration
import http.client
import json
import os
import subprocess
import sys
from pathlib import Path
import threading
import time
import urllib.error
from urllib.parse import urlsplit


A1_ID = 'r550_31212'
B1_ID = 'r550_31181'
B1_CENTER = 'http://127.0.0.1:18882'
PANEL_ORIGINS = {
    A1_ID: 'http://127.0.0.1:18876',
    B1_ID: 'http://127.0.0.1:18881',
}
LEASE_REQUEST_TIMEOUT = .42


class LeaseConnection:
    """Keep one authenticated status channel per vehicle while JES is polling."""

    def __init__(self, origin):
        destination = urlsplit(origin)
        self.connection = http.client.HTTPConnection(destination.hostname, destination.port)
        self.lock = threading.Lock()
        self.authorization = None

    def renew(self, headers):
        if not self.lock.acquire(blocking=False):
            return 503, {'error': '上一条车辆续租请求仍在处理'}
        try:
            if self.authorization != headers['Authorization']:
                self.connection.close()
                self.authorization = headers['Authorization']
            deadline = time.monotonic() + LEASE_REQUEST_TIMEOUT
            for attempt in range(2):
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self.connection.timeout = remaining
                try:
                    if self.connection.sock is not None:
                        self.connection.sock.settimeout(remaining)
                    self.connection.request('GET', '/api/status',
                                            headers={**headers, 'X-R550-Renew-Lease': 'active'})
                    with self.connection.getresponse() as response:
                        payload = json.load(response)
                        if response.status != 200:
                            return response.status, {'error': '车端尚未确认请求'}
                        return 200, payload
                except (OSError, http.client.HTTPException, ValueError) as error:
                    self.connection.close()
                    # The vehicle closes idle HTTP sockets. A fast EOF can be
                    # retried within this poll's budget. A timeout ends this poll.
                    if (attempt or not isinstance(error,(ConnectionError,http.client.RemoteDisconnected))
                            or deadline - time.monotonic() < .05):
                        break
            return 503, {'error': '未收到车辆续租响应'}
        finally:
            self.lock.release()

    def close(self):
        with self.lock:
            self.connection.close()
            self.authorization = None


def b1_session(request):
    try:
        with request(B1_CENTER+'/api/session', timeout=.6) as response:
            session = json.load(response)
        if session.get('vehicle_id') == B1_ID and session.get('rigid_body_id') == 17:
            return session
    except (OSError, ValueError):
        pass
    return {'connected': False, 'connection_message': '车辆连接窗口暂不可用'}


def ensure_b1_center(request, script):
    if b1_session(request).get('vehicle_id') == B1_ID:
        return
    executable = Path(sys.executable)
    windowless = executable.with_name('pythonw.exe')
    subprocess.Popen(
        [str(windowless if windowless.is_file() else executable), '-u', str(script), '--b1', '--no-browser'],
        cwd=str(script.parent), creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0) if os.name == 'nt' else 0,
    )


def snapshot(center, request):
    sessions = {A1_ID: center.session(), B1_ID: b1_session(request)}
    registry = {vehicle['id']: vehicle for vehicle in center.registry['vehicles']}
    rows = []
    for vehicle_id, origin in PANEL_ORIGINS.items():
        vehicle = registry[vehicle_id]
        session = sessions[vehicle_id]
        connected = (
            session.get('connected') is True
            and session.get('vehicle_id') == vehicle_id
            and session.get('rigid_body_id') == vehicle['rigid_body_id']
            and isinstance(session.get('token'), str)
        )
        rows.append({
            'heading_offset_rad': (heading_calibration.read_b1_heading() if vehicle_id == B1_ID else
                                   center.field_config['heading']),
            'id': vehicle_id, 'rigid_body_id': vehicle['rigid_body_id'],
            'rigid_body_name': vehicle['rigid_body_name'], 'robot_ip': vehicle['robot_ip'],
            'connected': connected, 'connecting': bool(session.get('connecting')),
            'can_connect': bool(session.get('connect_key')),
            'message': session.get('connection_message') or '等待车辆连接',
            'token': session['token'] if connected else None, 'panel_origin': origin,
        })
    return {'vehicles': rows, 'registry': center.registry, 'connect_key': center.connect_key}


def action(center, request, vehicle_id, operation, authorization):
    if vehicle_id not in PANEL_ORIGINS or operation not in ('connect', 'stop', 'estop', 'status', 'jes-lease'):
        return 404, {'error': '未知车辆或操作'}
    session = center.session() if vehicle_id == A1_ID else b1_session(request)
    if operation == 'connect':
        if not hmac.compare_digest(authorization, 'Bearer '+center.connect_key):
            return 401, {'error': '本机连接会话已变化'}
        if vehicle_id == A1_ID and center.app is not None:
            if not session.get('connected'):
                center.app.events.put(('connect_saved', None))
            return 200, {'ok': True}
        if vehicle_id != B1_ID or not session.get('connect_key'):
            return 503, {'error': '车辆连接窗口暂不可用'}
        target = B1_CENTER+'/api/connect'
        headers = {'Origin': B1_CENTER, 'Authorization': 'Bearer '+session['connect_key']}
        payload = b''
    else:
        token = session.get('token')
        if (not session.get('connected') or session.get('vehicle_id') != vehicle_id
                or not token or not hmac.compare_digest(authorization, 'Bearer '+token)):
            return 401, {'error': '该车辆未连接或会话已更换'}
        origin = PANEL_ORIGINS[vehicle_id]
        headers = {'Origin': origin, 'Authorization': 'Bearer '+token, 'Content-Type': 'application/json'}
        if operation == 'jes-lease':
            return center.jes_leases[vehicle_id].renew(headers)
        target = origin+'/api/'+operation
        payload = None if operation == 'status' else b'{}'
    try:
        with request(target, data=payload, headers=headers,timeout=3) as response:
            return response.status, json.load(response)
    except urllib.error.HTTPError as exc:
        return exc.code, {'error': '车端尚未确认请求'}
    except (OSError, ValueError):
        return 503, {'error': '未收到车辆响应'}
