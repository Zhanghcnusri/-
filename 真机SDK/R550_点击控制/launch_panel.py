#!/usr/bin/env python3
"""Windows launcher: DPAPI credentials, deployment, loopback tunnel, browser.

Requires paramiko (already available on the current Windows computer).
Optional persistent credentials are encrypted for the current Windows user.
"""
import base64
import hashlib
import http.client
import ipaddress
import json
import os
from pathlib import Path
import queue
import secrets
import select
import shlex
import socketserver
import socket
import threading
import time
import urllib.request
import webbrowser
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent))
from windows_credentials import load_password, save_password, forget_password
from shared_session import read_session, publish_session, clear_session

PORT = int(os.environ.get('R550_PANEL_PORT', '18876'))
CENTER_PORT = int(os.environ.get('R550_CENTER_PORT', '18879'))
ROS_DOMAIN = int(os.environ.get('R550_ROS_DOMAIN', '4'))
LOCAL_ROS = os.environ.get('R550_LOCAL_ROS') == '1'
ROOT = Path(__file__).resolve().parent
DIAGNOSTIC_LOCK = threading.Lock()


def connection_log(event, **fields):
    """Bounded metadata only: never record requests, credentials, or tokens."""
    try:
        folder = Path(os.environ.get('LOCALAPPDATA', str(ROOT)))/'R550Control'
        folder.mkdir(parents=True, exist_ok=True)
        path = folder/'connection_diagnostics.jsonl'
        row = dict(time=time.strftime('%Y-%m-%d %H:%M:%S'), event=event, **fields)
        with DIAGNOSTIC_LOCK:
            if path.exists() and path.stat().st_size > 512000:
                path.replace(path.with_suffix('.previous.jsonl'))
            with path.open('a', encoding='utf-8') as f:
                f.write(json.dumps(row, ensure_ascii=False)+'\n')
    except OSError:
        pass


def monitor_backend(client, channel, token, stop_event, report):
    """Read status while the launcher owns the session; never renew motion lease."""
    connection = http.client.HTTPConnection('127.0.0.1', PORT, timeout=2.)
    failures = 0
    try:
        while not stop_event.is_set():
            try:
                while channel.recv_ready():
                    # Drain output so ROS diagnostics cannot block the SSH process.
                    chunk = channel.recv(16384).decode('utf-8', 'replace')
                    connection_log('backend_output', text=chunk.replace(token, '[redacted]')[-2000:])
                transport = client.get_transport()
                if not transport or not transport.is_active():
                    report('SSH 连接已断开；车辆无线链路或 SSH 会话中断。')
                    connection_log('ssh_disconnected')
                    return
                if channel.exit_status_ready():
                    code = channel.recv_exit_status()
                    report('车端控制服务已退出（退出码 '+str(code)+'），请重新连接；详细原因已记录。')
                    connection_log('backend_exited', exit_code=code)
                    return
                start = time.monotonic()
                connection.request('GET', '/api/status', headers={'Authorization': 'Bearer '+token})
                with connection.getresponse() as response:
                    payload = response.read()
                    if response.status != 200:
                        raise OSError('Vehicle status HTTP '+str(response.status))
                    status = json.loads(payload)
                elapsed = round((time.monotonic()-start)*1000)
                if failures:
                    connection_log('status_recovered', failures=failures, elapsed_ms=elapsed)
                failures = 0
                report('已连接，车辆反馈正常' if not status.get('health') else '已连接；'+str(status['health']))
            except Exception as exc:
                connection.close()
                failures += 1
                if failures == 1 or failures % 10 == 0:
                    connection_log('status_failed', failures=failures, error_type=type(exc).__name__)
                report('SSH 会话存在，但未收到车辆状态（连续 '+str(failures)+' 次）；当前通信不稳定。')
            stop_event.wait(3.)

    finally:
        connection.close()


def connection_error_message(exc):
    detail = str(exc).strip()
    name = type(exc).__name__
    if isinstance(exc, (TimeoutError, socket.timeout)):
        return '车辆连接超时：电脑未及时收到小车的 TCP / SSH 响应；尚不能定位是哪一段链路，也不是密码框未填写。'
    if isinstance(exc, EOFError):
        return 'SSH 通道被关闭（EOF）：连接已失效，请检查小车无线链路后重试。'
    if name == 'AuthenticationException' and 'timeout' not in detail.lower():
        return '小车密码认证失败，请在连接窗口更新该账号的密码。'
    if 'authentication timeout' in detail.lower():
        return 'SSH 认证等待超时：没有及时收到认证结果，尚不能判断密码是否正确。'
    return detail or (name+'：连接中断，未收到进一步诊断。')


class Tunnel(socketserver.ThreadingTCPServer):
    allow_reuse_address = os.name != 'nt'
    daemon_threads = True

    def server_bind(self):
        if os.name == 'nt':
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


class Forward(socketserver.BaseRequestHandler):
    def handle(self):
        channel = None
        started = time.monotonic()
        try:
            # Commands/heartbeats are small: do not wait for TCP packet batching.
            self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            channel = self.server.transport.open_channel('direct-tcpip', ('127.0.0.1', PORT), self.client_address, timeout=3.)
            self.request.settimeout(4.)
            while not self.server.closing.is_set():
                ready, _, _ = select.select([self.request, channel], [], [], .2)
                if self.request in ready:
                    data = self.request.recv(65536)
                    if not data:
                        break
                    channel.sendall(data)
                if channel in ready:
                    data = channel.recv(65536)
                    if not data:
                        break
                    self.request.sendall(data)
        except Exception as exc:
            connection_log('tunnel_request_failed', error_type=type(exc).__name__, elapsed_ms=round((time.monotonic()-started)*1000))
        finally:
            if channel is not None:
                try:
                    channel.close()
                except (EOFError, OSError):
                    pass


def bounded_sftp(client):
    import paramiko
    channel = client.get_transport().open_session(timeout=6.)
    channel.settimeout(6.)
    def expire():
        try:
            channel.close()
        except (EOFError, OSError):
            pass
    timer = threading.Timer(8., expire)
    timer.daemon = True
    timer.start()
    try:
        channel.invoke_subsystem('sftp')
        return paramiko.SFTPClient(channel)
    except Exception:
        channel.close()
        raise
    finally:
        timer.cancel()


def deploy(client, token):
    sftp = bounded_sftp(client)
    robot_ip = client.get_transport().sock.getpeername()[0]
    try:
        remote_home = sftp.normalize('.')
        folder = remote_home+'/.r550_click_panel'
        try:
            sftp.mkdir(folder, mode=0o700)
        except IOError:
            sftp.stat(folder)
        sftp.chmod(folder, 0o700)
        for name in ('robot_panel_server.py', 'panel.html', 'r550_supervised_check.py', 'chassis_bootstrap.py',
                     'embedded_panel.css', 'embedded_panel.js', 'field_navigation.py', 'field_route.py', 'jes_course.py',
                     'field_navigation.json'):
            raw = (ROOT/name).read_bytes().replace(b'\r\n', b'\n')
            if name == 'field_navigation.json' and robot_ip == '192.168.31.181':
                field = json.loads(raw)
                record_path = ROOT.parent/'动捕控制中心'/'heading_31181.json'
                field.update(body=17, heading=None)
                try:
                    record = json.loads(record_path.read_text(encoding='utf-8'))
                    if record['body'] == 17 and record['robot'] == robot_ip:
                        field['heading'] = record['heading']
                except (OSError, ValueError, KeyError, TypeError):
                    pass
                raw = json.dumps(field).encode()
            with sftp.open(folder+'/'+name, 'wb') as f:
                f.write(raw)
            sftp.chmod(folder+'/'+name, 0o600)
        token_file = folder+'/session_'+secrets.token_hex(8)+'.token'
        with sftp.open(token_file, 'w') as f:
            f.write(token)
        sftp.chmod(token_file, 0o600)
    finally:
        sftp.close()
    return folder, token_file


def command(folder, token_file, robot_ip):
    local_ros = 'ROS_LOCALHOST_ONLY=1 ' if LOCAL_ROS else ''
    return ('source /opt/ros/humble/setup.bash && '
            'source "$HOME/wheeltec_ros2/install/setup.bash" && '
            f'export ROS_DOMAIN_ID={ROS_DOMAIN} ROS2CLI_NO_DAEMON=1 '
            f'R550_PANEL_PORT={PORT} R550_CENTER_PORT={CENTER_PORT} '
            f'R550_ROBOT_IP={ipaddress.IPv4Address(robot_ip)} {local_ros}&& '
            'echo PANEL_PID=$$ && exec python3 -u '+shlex.quote(folder+'/robot_panel_server.py')+
            ' --token-file '+shlex.quote(token_file))


def open_backend(client, folder, token_file, progress=lambda s: None):
    channel = client.get_transport().open_session(timeout=5.)
    channel.set_combine_stderr(True)
    robot_ip = client.get_transport().sock.getpeername()[0]
    channel.exec_command('bash -lc '+shlex.quote(command(folder, token_file, robot_ip)))
    output = ''
    pid = None
    end = time.monotonic()+68.
    while time.monotonic() < end:
        if channel.recv_ready():
            output += channel.recv(65536).decode('utf-8', 'replace')
            for line in output.splitlines():
                if line.startswith('PANEL_PID='):
                    pid = int(line.split('=', 1)[1])
            if 'READY\n' in output:
                return channel, pid
        if channel.exit_status_ready():
            while channel.recv_ready():
                output += channel.recv(65536).decode('utf-8', 'replace')
            hint = '\n车端端口被占用：请关闭旧启动器，或等约60秒重试。' if 'Address already in use' in output else ''
            if '保护' in output and 'Address already in use' not in output:
                hint = '\n这是车端保护启动/状态检查失败，不是文件打不开；未允许任何运动。'
            raise RuntimeError('车端启动未成功：\n'+output[-2600:]+hint)
        time.sleep(.1)
    channel.close()
    raise RuntimeError('车端连接超时：'+output[-1200:])


def stop_request(token):
    req = urllib.request.Request(f'http://127.0.0.1:{PORT}/api/stop', data=b'{}',
                                 headers={'Authorization': 'Bearer '+token, 'Content-Type': 'application/json'}, method='POST')
    with urllib.request.build_opener(urllib.request.ProxyHandler({})).open(req, timeout=2.) as response:
        return json.load(response)


class App:
    def __init__(self):
        import tkinter as tk
        from tkinter import ttk, messagebox
        self.tk, self.messagebox = tk, messagebox
        self.root = tk.Tk()
        self.root.title('R550 点击控制 v4 · 连接小车')
        self.root.geometry('550x515')
        self.root.resizable(False, False)
        self.events = queue.Queue()
        self.closing = threading.Event()
        self.client = self.tunnel = self.channel = self.pid = self.token_file = None
        self.token = None
        self.connected = False
        self.tunnel_serving = False
        self.working = False
        self.connection_message = '等待连接'
        self.monitor_stop = None
        self.monitor_thread = None
        self.ip = tk.StringVar(value='192.168.31.212')
        self.user = tk.StringVar(value='wheeltec')
        self.password = tk.StringVar()
        self.remember = tk.BooleanVar(value=True)
        self.status = tk.StringVar(value='首次输入密码；连接成功后可加密记住。连接不会使能运动。')
        frame = ttk.Frame(self.root, padding=26)
        frame.pack(fill='both', expand=True)
        ttk.Label(frame, text='R550 小车点击控制', font=('Microsoft YaHei', 19, 'bold')).pack(anchor='w')
        ttk.Label(frame, text='连接一次，然后在网页中设置速度、点击方向。', foreground='#657986').pack(anchor='w', pady=(7, 19))
        form = ttk.Frame(frame)
        form.pack(fill='x')
        self.entries = []
        for row, (label, variable, show) in enumerate([('小车 IP', self.ip, ''), ('用户名', self.user, ''), ('系统密码', self.password, '●')]):
            ttk.Label(form, text=label).grid(row=row, column=0, sticky='w', pady=7, padx=(0, 16))
            entry = ttk.Entry(form, textvariable=variable, show=show, width=36)
            entry.grid(row=row, column=1, sticky='ew', pady=7)
            self.entries.append(entry)
        form.columnconfigure(1, weight=1)
        self.entries[-1].focus_set()
        ttk.Checkbutton(frame, text='记住密码（Windows 当前用户加密保存）', variable=self.remember).pack(anchor='w', pady=(10, 0))
        ttk.Button(frame, text='忘记此账号的已保存密码', command=self.forget_saved_password).pack(anchor='w', pady=(5, 0))
        self.connect_button = ttk.Button(frame, text='连接小车并打开控制面板', command=self.connect)
        self.connect_button.pack(fill='x', pady=(18, 8))
        self.open_button = ttk.Button(frame, text='重新打开面板', command=self.open_browser, state='disabled')
        self.open_button.pack(fill='x')
        ttk.Label(frame, textvariable=self.status, wraplength=460, foreground='#35647a').pack(anchor='w', pady=(15, 0))
        ttk.Label(frame, text='请保持本窗口打开 · 关闭时请求停车 · 连接不自动运动', foreground='#8796a1').pack(anchor='w', pady=(10, 0))
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.root.after(100, self.poll)

    def forget_saved_password(self):
        try:
            forget_password(str(ipaddress.IPv4Address(self.ip.get().strip())), self.user.get().strip())
            self.password.set('')
            self.status.set('已删除此账号的本机保存密码，下次连接需重新输入。')
        except Exception as exc:
            self.messagebox.showerror('删除失败', str(exc))

    def poll(self):
        try:
            while True:
                kind, data = self.events.get_nowait()
                if kind == 'status':
                    self.connection_message = data
                    self.status.set(data)
                elif kind == 'connect_saved':
                    if not self.working and not self.connected:
                        self.connect()
                elif kind == 'hostkey':
                    message, event, answer = data
                    answer.append(self.messagebox.askyesno('确认小车身份', message))
                    event.set()
                elif kind == 'success':
                    self.connected = True
                    self.working = False
                    self.open_button.configure(state='normal')
                    self.status.set('已连接。控制面板已打开，请保持本窗口运行。')
                    self.connection_message = '已连接，车辆保护就绪'
                    self.open_browser()
                elif kind == 'error':
                    self.connection_message = data
                    self.working = False
                    self.connect_button.configure(state='normal')
                    for entry in self.entries:
                        entry.configure(state='normal')
                    self.status.set('连接未完成，可检查后重试。')
                    if not getattr(self, 'quiet_errors', False):
                        self.messagebox.showerror('连接未完成', data)
        except queue.Empty:
            pass
        if self.connected and (self.client is None or not self.client.get_transport() or not self.client.get_transport().is_active() or self.channel.exit_status_ready()):
            transport = self.client.get_transport() if self.client else None
            if transport and transport.is_active():
                reason = '车端控制服务已退出（退出码 '+str(self.channel.recv_exit_status())+'）。可使用已保存账号重新连接。'
                while self.channel.recv_ready():
                    text = self.channel.recv(16384).decode('utf-8', 'replace')
                    connection_log('backend_output', text=text.replace(self.token or '', '[redacted]')[-2000:])
            else:
                reason = 'SSH 连接已断开，车辆通信链路中断。可使用已保存账号重新连接。'
            connection_log('session_ended', reason=reason)
            self.cleanup()
            self.open_button.configure(state='disabled')
            self.connect_button.configure(state='normal')
            for entry in self.entries:
                entry.configure(state='normal')
            self.status.set(reason)
            self.connection_message = reason
        if not self.closing.is_set():
            self.root.after(100, self.poll)

    def open_browser(self):
        if self.token:
            webbrowser.open(f'http://127.0.0.1:{PORT}/#token='+self.token)

    def connect(self):
        if self.working or self.connected:
            return
        # Release resources from any previous failed/expired session.
        self.cleanup()
        try:
            host = str(ipaddress.IPv4Address(self.ip.get().strip()))
        except ValueError:
            self.messagebox.showerror('IP 格式', '请输入小车 IPv4 地址，例如 192.168.31.212。')
            return
        username, password = self.user.get().strip(), self.password.get()
        remember = self.remember.get()
        if username and not password:
            try:
                password = load_password(host, username)
            except Exception:
                self.messagebox.showerror('读取密码失败', '无法解密已保存密码，请重新输入；可点击“忘记此账号的已保存密码”。')
                return
        if not username or not password:
            self.messagebox.showerror('填写信息', '请填写用户名和小车系统密码。')
            return
        self.password.set('')
        self.working = True
        self.connect_button.configure(state='disabled')
        for entry in self.entries:
            entry.configure(state='disabled')
        threading.Thread(target=self.worker, args=(host, username, password, remember), daemon=True).start()

    def worker(self, host, username, password, remember=False):
        try:
            import paramiko
            app = self
            class OncePolicy(paramiko.MissingHostKeyPolicy):
                def missing_host_key(self, client, hostname, key):
                    fingerprint = base64.b64encode(hashlib.sha256(key.asbytes()).digest()).decode().rstrip('=')
                    event, answer = threading.Event(), []
                    message = ('首次连接此小车，请核对 IP 和 SSH 主机指纹：\n\n'+hostname+'\nSHA256:'+fingerprint+
                               '\n\n确定这是你的小车吗？确认后将保存主机指纹，之后自动核对。')
                    app.events.put(('hostkey', (message, event, answer)))
                    if not event.wait(90) or not answer or not answer[0]:
                        raise paramiko.SSHException('未确认小车身份')
                    trust_file = Path(os.environ.get('LOCALAPPDATA', str(Path.home())))/'R550Control'/'known_hosts'
                    trust_file.parent.mkdir(parents=True, exist_ok=True)
                    client.get_host_keys().add(hostname, key.get_name(), key)
                    client.save_host_keys(str(trust_file))
            try:
                self.tunnel = Tunnel(('127.0.0.1', PORT), Forward)
            except OSError as exc:
                raise RuntimeError('本机控制端口仍被占用。请先在旧面板点击停止，确认停稳，关闭旧连接窗口，再重新连接。') from exc
            self.tunnel.closing = self.closing
            self.events.put(('status', '正在建立 SSH 连接……'))
            self.client = paramiko.SSHClient()
            known = Path.home()/'.ssh'/'known_hosts'
            if known.exists():
                self.client.load_host_keys(str(known))
            trust_file = Path(os.environ.get('LOCALAPPDATA', str(Path.home())))/'R550Control'/'known_hosts'
            if trust_file.exists():
                self.client.load_host_keys(str(trust_file))
            self.client.set_missing_host_key_policy(OncePolicy())
            self.client.connect(host, username=username, password=password, look_for_keys=False,
                                allow_agent=False, timeout=10, auth_timeout=10, banner_timeout=10,
                                channel_timeout=8)
            self.client.get_transport().sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            try:
                if remember:
                    save_password(host, username, password)
                else:
                    forget_password(host, username)
            except Exception:
                self.events.put(('status', '已登录，但本机密码保存未完成；本次连接继续。'))
            password = None
            self.client.get_transport().set_keepalive(3)
            self.token = secrets.token_urlsafe(32)
            self.events.put(('status', '正在上传面板和保护程序……'))
            folder, self.token_file = deploy(self.client, self.token)
            self.events.put(('status', '正在检查/启动原厂底盘并连接保护（通常10～30秒，首次最多约60秒）……'))
            self.channel, self.pid = open_backend(self.client, folder, self.token_file)
            self.tunnel.transport = self.client.get_transport()
            self.tunnel_serving = True
            threading.Thread(target=self.tunnel.serve_forever, daemon=True).start()
            self.monitor_stop = threading.Event()
            self.monitor_thread = threading.Thread(target=monitor_backend,
                args=(self.client, self.channel, self.token, self.monitor_stop,
                      lambda message: self.events.put(('status', message))), daemon=True)
            self.monitor_thread.start()
            try:
                publish_session(host, username, self.token)
            except OSError:
                connection_log('session_share_unavailable')
            connection_log('session_started', host=host)
            self.events.put(('success', None))
        except Exception as exc:
            self.cleanup()
            self.events.put(('error', connection_error_message(exc)))
        finally:
            password = None

    def cleanup(self):
        if self.token:
            try:
                clear_session(self.token)
            except OSError:
                pass
        monitor_stop = getattr(self, 'monitor_stop', None)
        if monitor_stop is not None:
            monitor_stop.set()
        monitor_thread = getattr(self, 'monitor_thread', None)
        if monitor_thread is not None and monitor_thread is not threading.current_thread():
            monitor_thread.join(timeout=2.5)
        self.monitor_stop = self.monitor_thread = None
        if self.token and self.tunnel_serving:
            try:
                stop_request(self.token)
                time.sleep(.8)
            except Exception:
                pass
        if self.client is not None:
            try:
                if self.pid is not None:
                    self.client.exec_command('kill -TERM '+str(int(self.pid)), timeout=2)
                if self.token_file:
                    sftp = bounded_sftp(self.client)
                    sftp.remove(self.token_file)
                    sftp.close()
            except Exception:
                pass
        if self.tunnel is not None:
            try:
                # shutdown() is only valid once serve_forever has started.
                if self.tunnel_serving:
                    self.tunnel.shutdown()
                self.tunnel.server_close()
            except Exception:
                pass
        if self.channel is not None:
            self.channel.close()
        if self.client is not None:
            self.client.close()
        self.client = self.tunnel = self.channel = self.pid = self.token_file = None
        self.connected = False
        self.tunnel_serving = False
        self.token = None

    def close(self):
        if self.working:
            self.messagebox.showinfo('连接进行中', '请等连接结束后再关闭。')
            return
        self.status.set('正在请求停车并关闭连接……')
        self.root.update_idletasks()
        self.cleanup()
        self.closing.set()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


if __name__ == '__main__':
    existing = read_session('192.168.31.212', 'wheeltec')
    if existing:
        webbrowser.open('http://127.0.0.1:18876/#token='+existing['token'])
    else:
        App().run()
