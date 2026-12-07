#!/usr/bin/env python3
import socket
import paramiko

HOST = "192.168.1.232"
sock = socket.socket()
sock.settimeout(8)
sock.connect((HOST, 22))
c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect(HOST, username="root", password="htnice", sock=sock,
          allow_agent=False, look_for_keys=False, timeout=10)
cmd = r"""
echo '=== ifaces ==='
ifconfig 2>/dev/null | grep -E '^[a-z]|inet '
echo '=== route ==='
ip route 2>/dev/null || route -n
echo '=== 4g ==='
ps aux | grep -E '[4]g_server|[c]onnect' | head
echo '=== center log ==='
grep -aE 'Connect to target|Network is unreachable|Connected to target' /tmp/xunhuan_ui.log | tail -8
"""
_, o, e = c.exec_command(cmd, timeout=20)
print(o.read().decode("utf-8", "replace"))
err = e.read().decode("utf-8", "replace")
if err.strip():
    print("ERR", err[:400])
c.close()
