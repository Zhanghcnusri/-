"""Receive-only NOKOV SDK dashboard. Standard library; Windows x64 Python 3.

The SDK runs in a child process so a stalled native connection cannot freeze
the local dashboard. No robot/ROS/SSH control interfaces exist in this tool.
"""
from __future__ import annotations

import argparse
import collections
import csv
import ctypes
from datetime import datetime
import ipaddress
import json
import math
import os
from pathlib import Path
import queue
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import webbrowser

ROOT = Path(__file__).resolve().parent
DEFAULTS = {'server_ip': '192.168.31.231', 'selected_body_id': 12,
            'selected_body_name': '31212', 'port': 18877,
            'stale_seconds': 0.5, 'record_hz': 10}


def decode_name(value):
    raw = bytes(value).split(b'\0', 1)[0]
    for encoding in ('utf-8', 'gb18030'):
        try:
            return raw.decode(encoding)
        except UnicodeDecodeError:
            pass
    return raw.decode('utf-8', errors='replace')


def safe_numbers(values):
    return [float(v) if math.isfinite(float(v)) else None for v in values]


def body_record(body, names):
    position = safe_numbers((body.x, body.y, body.z))
    quaternion = safe_numbers((body.qx, body.qy, body.qz, body.qw))
    values = position + quaternion
    reason = ''
    if any(v is None for v in values):
        reason = '存在非有限数值'
    elif any(abs(v) >= 9999990 for v in values):
        reason = '9999999 无效占位值／当前未识别'
    norm = None if any(v is None for v in quaternion) else math.sqrt(sum(v*v for v in quaternion))
    if not reason and abs(norm - 1) > 0.05:
        reason = '四元数模长异常'
    valid = not reason
    # params is preserved, but this SDK documents no reliable bit mapping.
    # On this actual system, both valid and placeholder bodies have params=0.
    return {'id': int(body.ID), 'name': names.get(int(body.ID), ''),
            'position_mm_raw': position,
            'position_m': [v/1000 for v in position] if valid else None,
            'quaternion_xyzw_raw': quaternion,
            'quaternion_xyzw': quaternion if valid else None,
            'quaternion_norm': norm, 'params_raw': int(body.params),
            'pose_valid': valid, 'invalid_reason': reason,
            'mean_error_raw': safe_numbers((body.MeanError,))[0]}


def worker(server_ip):
    # Vendor binding prints diagnostics on import: use an explicit JSON prefix.
    def emit(message):
        print('MOCAP_JSON ' + json.dumps(message, ensure_ascii=False, allow_nan=False), flush=True)

    sys.path.insert(0, str(ROOT / 'sdk'))
    from nokov.nokovsdk import PySDKClient, ServerDescription, DataDescriptions, MAX_RIGIDBODIES, MAX_MODELS
    lock = threading.Lock()
    latest = None
    arrivals = collections.deque(maxlen=2000)
    total = 0
    previous = None
    callback_errors = 0
    names = {}
    client = PySDKClient()
    emit({'kind': 'connecting', 'sdk_version': '.'.join(str(v) for v in client.PyNokovVersion())})
    ret = client.Initialize(server_ip.encode('ascii'))
    emit({'kind': 'initialized', 'initialize_code': ret})
    if ret != 0:
        return 2
    desc = ServerDescription()
    desc_ret = client.PyGetServerDescription(desc)
    emit({'kind': 'server', 'description_code': desc_ret,
          'host_present': bool(desc.HostPresent), 'host_app': decode_name(desc.szHostApp),
          'host_app_version': list(desc.HostAppVersion)})
    descriptions = ctypes.POINTER(DataDescriptions)()
    description_ret = client.PyGetDataDescriptions(descriptions)
    if description_ret == 0 and descriptions:
        n = descriptions.contents.nDataDescriptions
        if 0 <= n <= MAX_MODELS:
            for i in range(n):
                item = descriptions.contents.arrDataDescriptions[i]
                if item.type == 1 and item.Data.RigidBodyDescription:
                    b = item.Data.RigidBodyDescription.contents
                    names[int(b.ID)] = decode_name(b.szName)
    emit({'kind': 'names', 'names': names, 'description_code': description_ret})

    def receive(ptr, user):
        nonlocal latest, total, previous, callback_errors
        try:
            if not ptr:
                return
            frame = ptr.contents
            identity = (int(frame.iFrame), int(frame.iTimeStamp))
            now = time.monotonic()
            with lock:
                if identity == previous:
                    return
                previous = identity
                if not 0 <= frame.nRigidBodies <= MAX_RIGIDBODIES:
                    raise ValueError('rigid body count outside SDK capacity')
                # Copy all native-backed values before returning from callback.
                bodies = [body_record(frame.RigidBodies[i], names) for i in range(frame.nRigidBodies)]
                total += 1
                arrivals.append(now)
                while arrivals and now-arrivals[0] > 2:
                    arrivals.popleft()
                latest = {'frame_number': identity[0], 'source_timestamp_ms': identity[1],
                          'received_monotonic': now, 'received_wall_time': time.time(),
                          'rigid_bodies': bodies, 'marker_sets': int(frame.nMarkerSets),
                          'unlabeled_markers': int(frame.nOtherMarkers), 'params_raw': int(frame.params)}
        except Exception as e:
            callback_errors += 1
            if callback_errors <= 3:
                emit({'kind': 'callback_error', 'message': str(e)})

    client.PySetDataCallback(receive, None)
    emit({'kind': 'listening'})
    last_sent = None
    last_emit = 0
    while True:
        time.sleep(0.05)
        with lock:
            current = latest
            rate = ((len(arrivals)-1)/(arrivals[-1]-arrivals[0])
                    if len(arrivals) > 1 and arrivals[-1] > arrivals[0] else 0)
            count = total
        now = time.monotonic()
        if current is not None and (current['received_monotonic'] != last_sent or now-last_emit > 1):
            emit({'kind': 'frame', 'frame': current, 'total_frames': count,
                  'receive_hz': rate if now-current['received_monotonic'] < 0.5 else 0,
                  'callback_errors': callback_errors})
            last_sent = current['received_monotonic']
            last_emit = now


class Receiver:
    def __init__(self, config):
        self.config = config
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.child = None
        self.connection = 'connecting'
        self.info = {}
        self.frame = None
        self.names = {}
        self.receive_hz = 0
        self.total_frames = 0
        self.previous_session_frames = 0
        self.errors = collections.deque(maxlen=8)
        self.events = collections.deque(maxlen=12)
        self.record_error = ''
        self.record_samples = 0
        self.last_record = -float('inf')
        self.last_record_frame = None
        self.process_started = 0
        self.started_wall = time.time()
        self.log_dir = ROOT / 'logs' / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        self.log_dir.mkdir(parents=True, exist_ok=False)
        self.raw_file = (self.log_dir / 'frames_10hz.jsonl').open('w', encoding='utf-8', buffering=1)
        self.csv_file = (self.log_dir / 'rigid_bodies_10hz.csv').open('w', encoding='utf-8-sig', newline='', buffering=1)
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow(['received_unix_s', 'frame_number', 'source_timestamp_ms', 'body_id', 'body_name',
                              'pose_valid', 'x_m', 'y_m', 'z_m', 'qx', 'qy', 'qz', 'qw', 'params_raw', 'invalid_reason'])
        self.diagnostics = (self.log_dir / 'receiver.log').open('w', encoding='utf-8', buffering=1)
        (self.log_dir / 'session.json').write_text(json.dumps({
            'config': config, 'started_local': datetime.now().astimezone().isoformat(),
            'sdk_position_unit': 'mm (official Python example)', 'display_position_unit': 'm',
            'recording': 'latest snapshots at up to 10 Hz; not every received SDK frame',
            'validity': 'finite values, no 9999999 placeholder, abs(quaternion norm - 1) <= 0.05; raw params not decoded',
            'source_clock': 'server epoch milliseconds; clocks not synchronized or latency-calibrated',
            'robot_body_mapping': {'id': config['selected_body_id'],
                                   'name': config['selected_body_name'], 'source': 'receiver configuration'},
        }, ensure_ascii=False, indent=2), encoding='utf-8')

    def event(self, value):
        line = datetime.now().strftime('%H:%M:%S') + ' ' + value
        with self.lock:
            self.events.append(line)
        self.diagnostics.write(line + '\n')

    def handle(self, message):
        kind = message.get('kind')
        with self.lock:
            if kind == 'frame':
                self.frame = message['frame']
                self.receive_hz = message['receive_hz']
                self.total_frames = self.previous_session_frames + message['total_frames']
                self.connection = 'receiving'
                self.info['callback_errors'] = message['callback_errors']
            elif kind == 'names':
                self.names = message['names']
            elif kind == 'callback_error':
                self.errors.append(message['message'])
            elif kind == 'initialized':
                self.info.update(message)
                self.connection = 'waiting' if message['initialize_code'] == 0 else 'connection_failed'
            elif kind in ('server', 'connecting'):
                self.info.update({k:v for k,v in message.items() if k != 'kind'})
        if kind == 'frame':
            self.record(message['frame'])
        else:
            self.event(json.dumps(message, ensure_ascii=False))

    def record(self, frame):
        now = frame['received_monotonic']
        key = (frame['frame_number'], frame['source_timestamp_ms'])
        if key == self.last_record_frame or now-self.last_record < 1/self.config['record_hz']:
            return
        self.last_record, self.last_record_frame = now, key
        try:
            self.raw_file.write(json.dumps(frame, ensure_ascii=False, allow_nan=False) + '\n')
            for body in frame['rigid_bodies']:
                pose = (body['position_m'] + body['quaternion_xyzw']) if body['pose_valid'] else ['']*7
                self.writer.writerow([frame['received_wall_time'], frame['frame_number'], frame['source_timestamp_ms'],
                                      body['id'], body['name'], body['pose_valid'], *pose,
                                      body['params_raw'], body['invalid_reason']])
            self.csv_file.flush()
            self.record_samples += 1
        except OSError as e:
            self.record_error = str(e)

    def run(self):
        while not self.stop.is_set():
            with self.lock:
                self.previous_session_frames = self.total_frames
                self.connection = 'connecting'
                self.process_started = time.monotonic()
                self.frame = None
            self.event('启动 SDK 接收进程：' + self.config['server_ip'])
            self.child = subprocess.Popen([sys.executable, '-u', str(Path(__file__).resolve()), '--worker',
                                           '--server', self.config['server_ip']],
                                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                          encoding='utf-8', errors='replace',
                                          env={**os.environ, 'PYTHONIOENCODING': 'utf-8'},
                                          creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
            try:
                for line in self.child.stdout:
                    if self.stop.is_set():
                        break
                    if line.startswith('MOCAP_JSON '):
                        try:
                            self.handle(json.loads(line[len('MOCAP_JSON '):]))
                        except (ValueError, KeyError, TypeError) as e:
                            self.event('消息处理失败：' + str(e))
                    else:
                        self.diagnostics.write(line)
                self.child.wait(timeout=3)
            except Exception as e:
                self.event('接收进程异常：' + str(e))
                if self.child.poll() is None:
                    self.child.kill()
            with self.lock:
                self.connection = 'connection_failed'
            if not self.stop.is_set():
                self.event('连接结束，3 秒后重试。')
                self.stop.wait(3)

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            frame = self.frame
            age = None if frame is None else max(0, now-frame['received_monotonic'])
            fresh = age is not None and age < self.config['stale_seconds']
            state = self.connection
            if frame is not None and not fresh:
                state = 'stale'
            bodies = [] if frame is None else [{**b, 'fresh_pose_valid': bool(fresh and b['pose_valid'])}
                                                for b in frame['rigid_bodies']]
            return {'server_ip': self.config['server_ip'], 'connection': state, 'frame_age_seconds': age,
                    'fresh': fresh, 'receive_hz': self.receive_hz if fresh else 0, 'total_frames': self.total_frames,
                    'frame_number': frame['frame_number'] if frame else None,
                    'source_timestamp_ms': frame['source_timestamp_ms'] if frame else None,
                    'rigid_bodies': bodies, 'names': self.names,
                    'selected_body_id': self.config['selected_body_id'],
                    'selected_body_name': self.config['selected_body_name'],
                    'valid_body_count': sum(b['fresh_pose_valid'] for b in bodies),
                    'record_samples': self.record_samples, 'record_error': self.record_error,
                    'record_directory': str(self.log_dir), 'events': list(self.events), 'info': self.info,
                    'marker_sets': frame['marker_sets'] if frame else 0,
                    'unlabeled_markers': frame['unlabeled_markers'] if frame else 0,
                    'stale_seconds': self.config['stale_seconds'], 'record_hz': self.config['record_hz']}

    def close(self):
        self.stop.set()
        if self.child is not None and self.child.poll() is None:
            self.child.terminate()
            try:
                self.child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.child.kill()


def main():
    p = argparse.ArgumentParser(description='XingYing receive-only position dashboard')
    p.add_argument('--worker', action='store_true')
    p.add_argument('--server')
    p.add_argument('--port', type=int)
    p.add_argument('--no-browser', action='store_true')
    p.add_argument('--run-seconds', type=float, help='bounded verification session')
    a = p.parse_args()
    if a.worker:
        return worker(str(ipaddress.IPv4Address(a.server)))
    config = dict(DEFAULTS)
    if (ROOT/'config.json').exists():
        config.update(json.loads((ROOT/'config.json').read_text(encoding='utf-8-sig')))
    if a.server:
        config['server_ip'] = a.server
    if a.port:
        config['port'] = a.port
    config['server_ip'] = str(ipaddress.IPv4Address(config['server_ip']))
    if not 1024 <= config['port'] <= 65535 or config['record_hz'] != 10 or not 0.1 <= config['stale_seconds'] <= 5:
        raise ValueError('invalid port / record_hz / stale_seconds')

    holder = {}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def do_GET(self):
            expected_hosts = {f'127.0.0.1:{config["port"]}', f'localhost:{config["port"]}'}
            origin = self.headers.get('Origin')
            if self.headers.get('Host') not in expected_hosts or (origin and origin not in {'http://'+h for h in expected_hosts}):
                self.send_error(403)
                return
            receiver = holder['receiver']
            if self.path in ('/', '/panel.html'):
                data = (ROOT/'panel.html').read_bytes()
                content_type = 'text/html; charset=utf-8'
            elif self.path == '/api/status':
                data = json.dumps(receiver.snapshot(), ensure_ascii=False, allow_nan=False).encode('utf-8')
                content_type = 'application/json; charset=utf-8'
            elif self.path == '/api/download.csv':
                # Snapshot size; the live writer can continue appending safely.
                with (receiver.log_dir/'rigid_bodies_10hz.csv').open('rb') as f:
                    length = os.fstat(f.fileno()).st_size
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/csv; charset=utf-8')
                    self.send_header('Content-Disposition', 'attachment; filename="mocap_positions.csv"')
                    self.send_header('Content-Length', str(length))
                    self.send_header('Cache-Control', 'no-store')
                    self.end_headers()
                    while length > 0:
                        chunk = f.read(min(length, 65536))
                        if not chunk:
                            break
                        self.wfile.write(chunk)
                        length -= len(chunk)
                return
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            self.wfile.write(data)

    try:
        httpd = ThreadingHTTPServer(('127.0.0.1', config['port']), Handler)
    except OSError:
        print(f'端口 {config["port"]} 已被占用。若接收窗口已经打开，请使用原窗口；否则关闭占用程序后重试。')
        return 1
    receiver = Receiver(config)
    holder['receiver'] = receiver
    background = threading.Thread(target=receiver.run, daemon=True)
    background.start()
    http_thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    http_thread.start()
    url = f'http://127.0.0.1:{config["port"]}/'
    print('星影动捕接收面板：' + url, flush=True)
    print(f"默认小车：ID {config['selected_body_id']} / {config['selected_body_name']}；只接收动捕，不控制车辆。", flush=True)
    print('记录目录：' + str(receiver.log_dir), flush=True)
    print('保持此窗口打开。按 Ctrl+C 结束接收。', flush=True)
    if not a.no_browser:
        webbrowser.open(url)
    def stop_handler(signum, frame):
        receiver.stop.set()
    signal.signal(signal.SIGINT, stop_handler)
    signal.signal(signal.SIGTERM, stop_handler)
    deadline = time.monotonic() + a.run_seconds if a.run_seconds else float('inf')
    try:
        while not receiver.stop.wait(0.25) and time.monotonic() < deadline:
            # Watchdog also covers native DLL initialization/description calls.
            with receiver.lock:
                connecting = receiver.connection in ('connecting', 'waiting')
                hung = connecting and time.monotonic()-receiver.process_started > 20
            if hung and receiver.child is not None and receiver.child.poll() is None:
                receiver.event('SDK 初始化／等帧超时，重启接收进程。')
                receiver.child.kill()
    finally:
        summary = receiver.snapshot()
        receiver.close()
        background.join(timeout=5)
        httpd.shutdown()
        httpd.server_close()
        (receiver.log_dir/'final_status.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
        if not background.is_alive():
            receiver.raw_file.close()
            receiver.csv_file.close()
            receiver.diagnostics.close()
        print('接收已结束，记录已保存。', flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
