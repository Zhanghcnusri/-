import json
from pathlib import Path
import socket
import sys
import threading
from types import SimpleNamespace
import urllib.request

sdk = Path(__file__).resolve().parents[1] / '真机SDK'
sys.path[:0] = [str(sdk / '动捕控制中心'), str(sdk / 'R550_点击控制')]
import fleet
import robot_panel_server as robot


class Controller:
    def __init__(self):
        self.operations = []

    def status(self):
        return {'phase': 'IDLE', 'ready': True, 'action_id': 9, 'odom_fresh': True,
                'guard_fresh': True, 'navigation': {'phase': 'reached', 'target': [1, 2]}}

    def request(self, operation, data):
        self.operations.append(operation)
        return {'ok': True}


class Handler(robot.Handler):
    drop_next = False

    def valid_host(self):
        return self.headers['Host'] == self.server.origin.removeprefix('http://')

    def do_GET(self):
        if self.server.drop_next:
            self.server.drop_next = False
            self.connection.shutdown(socket.SHUT_RDWR)
            self.close_connection = True
            return
        super().do_GET()


class Server(robot.ThreadingHTTPServer):
    accepted = 0
    drop_next = False

    def get_request(self):
        self.accepted += 1
        return super().get_request()


def start(token):
    server = Server(('127.0.0.1', 0), Handler)
    server.origin = f'http://127.0.0.1:{server.server_port}'
    server.token = token
    server.controller = Controller()
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def local_request(url, data=None, headers=None, timeout=2):
    return urllib.request.urlopen(urllib.request.Request(url, data=data, headers=headers), timeout=timeout)


a1, b1 = start('A1-session'), start('B1-session')
servers = {fleet.A1_ID: a1, fleet.B1_ID: b1}
fleet.PANEL_ORIGINS = {key: server.origin for key, server in servers.items()}
robot.PANEL_ORIGINS = set(fleet.PANEL_ORIGINS.values())
leases = {key: fleet.LeaseConnection(server.origin) for key, server in servers.items()}


def session(vid):
    return {'vehicle_id': vid, 'connected': True, 'token': servers[vid].token}


fleet.b1_session = lambda _: session(fleet.B1_ID)
center = SimpleNamespace(session=lambda: session(fleet.A1_ID), jes_leases=leases)


def action(vid, op='jes-lease', token=None):
    return fleet.action(center, local_request, vid, op, 'Bearer ' + (token or session(vid)['token']))


try:
    for _ in range(20):
        for vid in servers:
            code, status = action(vid)
            assert code == 200 and status['phase'] == 'IDLE' and status['navigation']['target'] == [1, 2]
    assert a1.accepted == b1.accepted == 1
    assert a1.controller.operations == b1.controller.operations == ['heartbeat'] * 20

    a1.drop_next = True
    assert action(fleet.A1_ID)[0] == 200
    assert a1.accepted == 2 and a1.controller.operations == ['heartbeat'] * 21
    assert b1.accepted == 1

    a1.token = 'A1-session-reconnected'
    assert action(fleet.A1_ID, token='A1-session')[0] == 401
    assert a1.accepted == 2
    assert action(fleet.A1_ID)[0] == 200 and a1.accepted == 3

    with leases[fleet.A1_ID].lock:
        assert action(fleet.A1_ID)[0] == 503
        assert action(fleet.A1_ID, 'status')[0] == 200
        assert action(fleet.A1_ID, 'stop')[0] == 200
    assert a1.controller.operations[-2:] == ['heartbeat', 'stop']

    print('PASS: 20 polls per vehicle, one connection each, stale connection recovery, token rotation, and independent stop/status.')
finally:
    for lease in leases.values():
        lease.close()
    for server in servers.values():
        server.shutdown()
        server.server_close()
