"""Per-Windows-user DPAPI credential storage; no plaintext password file."""
import ctypes
from ctypes import wintypes
import hashlib
import json
import os
from pathlib import Path


class Blob(ctypes.Structure):
    _fields_ = [('size', wintypes.DWORD), ('data', ctypes.POINTER(ctypes.c_ubyte))]


def credential_path(host, username):
    key = hashlib.sha256((host+'\0'+username).encode('utf-8')).hexdigest()
    return Path(os.environ['LOCALAPPDATA'])/'R550Control'/'credentials'/(key+'.dpapi')


def crypt(raw, decrypt=False):
    if os.name != 'nt':
        raise OSError('Credential storage requires Windows DPAPI')
    buffer = ctypes.create_string_buffer(raw)
    source = Blob(len(raw), ctypes.cast(buffer, ctypes.POINTER(ctypes.c_ubyte)))
    output = Blob()
    dll = ctypes.WinDLL('crypt32', use_last_error=True)
    function = dll.CryptUnprotectData if decrypt else dll.CryptProtectData
    function.argtypes = [ctypes.POINTER(Blob), ctypes.c_void_p, ctypes.c_void_p,
                         ctypes.c_void_p, ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(Blob)]
    function.restype = wintypes.BOOL
    if not function(ctypes.byref(source), None, None, None, None, 1, ctypes.byref(output)):
        raise ctypes.WinError(ctypes.get_last_error())
    kernel = ctypes.WinDLL('kernel32', use_last_error=True)
    kernel.LocalFree.argtypes = [ctypes.c_void_p]
    kernel.LocalFree.restype = ctypes.c_void_p
    try:
        return ctypes.string_at(output.data, output.size)
    finally:
        kernel.LocalFree(output.data)


def save_password(host, username, password):
    p = credential_path(host, username)
    p.parent.mkdir(parents=True, exist_ok=True)
    raw = json.dumps({'host': host, 'username': username, 'password': password}, ensure_ascii=False).encode('utf-8')
    encrypted = crypt(raw)
    temp = p.with_suffix('.tmp')
    temp.write_bytes(encrypted)
    os.replace(temp, p)


def load_password(host, username):
    p = credential_path(host, username)
    if not p.exists():
        return None
    data = json.loads(crypt(p.read_bytes(), decrypt=True).decode('utf-8'))
    if data['host'] != host or data['username'] != username:
        raise ValueError('Credential account mismatch')
    return data['password']


def forget_password(host, username):
    credential_path(host, username).unlink(missing_ok=True)
