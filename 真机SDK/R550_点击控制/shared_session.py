"""Reuse the one local driving connection across both launchers (DPAPI at rest)."""
import ctypes
import ipaddress
import json
import os
from pathlib import Path
import secrets
from windows_credentials import crypt


def session_path():
    port = int(os.environ.get('R550_PANEL_PORT', '18876'))
    name = 'active_session.dpapi' if port == 18876 else f'active_session_{port}.dpapi'
    return Path(os.environ['LOCALAPPDATA'])/'R550Control'/name


def owner_alive(pid):
    if os.name != 'nt' or not isinstance(pid, int) or pid <= 0:
        return False
    kernel = ctypes.WinDLL('kernel32', use_last_error=True)
    kernel.OpenProcess.argtypes = [ctypes.c_ulong, ctypes.c_int, ctypes.c_ulong]
    kernel.OpenProcess.restype = ctypes.c_void_p
    handle = kernel.OpenProcess(0x1000, False, pid)
    if not handle:
        return False
    try:
        code = ctypes.c_ulong()
        kernel.GetExitCodeProcess.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_ulong)]
        kernel.GetExitCodeProcess.restype = ctypes.c_int
        return bool(kernel.GetExitCodeProcess(handle, ctypes.byref(code)) and code.value == 259)
    finally:
        kernel.CloseHandle.argtypes = [ctypes.c_void_p]
        kernel.CloseHandle(handle)


def read_session(host=None, username=None):
    try:
        data = json.loads(crypt(session_path().read_bytes(), decrypt=True))
        if (isinstance(data.get('host'), str) and ipaddress.IPv4Address(data['host'])
                and isinstance(data.get('username'), str) and data['username']
                and (host is None or host == data['host'])
                and (username is None or username == data['username'])
                and isinstance(data.get('token'), str) and len(data['token']) >= 32
                and owner_alive(data.get('pid'))):
            return data
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return None


def publish_session(host, username, token):
    path = session_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    raw = json.dumps(dict(host=host, username=username, token=token, pid=os.getpid())).encode()
    temp = path.with_name('session_'+secrets.token_hex(8)+'.tmp')
    try:
        temp.write_bytes(crypt(raw))
        os.replace(temp, path)
    finally:
        temp.unlink(missing_ok=True)


def clear_session(token):
    data = read_session()
    if data and data['pid'] == os.getpid() and data['token'] == token:
        session_path().unlink(missing_ok=True)
