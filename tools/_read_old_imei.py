#!/usr/bin/env python3
import socket
import paramiko

HOST = "192.168.101.230"
sock = socket.socket()
sock.settimeout(8)
sock.connect((HOST, 22))
c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect(HOST, username="root", password="htnice", sock=sock,
          allow_agent=False, look_for_keys=False, timeout=8)
cmd = r"""
d=/dev/ttyUSB2
stty -F "$d" 115200 -echo raw 2>/dev/null || true
timeout 0.2 cat "$d" >/dev/null 2>&1 || true
printf 'AT+GSN\r\n' > "$d"
sleep 0.4
timeout 1 cat "$d" 2>/dev/null | tr -cd '0-9A-Za-z:+ \n'
echo
printf 'ATI\r\n' > "$d"
sleep 0.4
timeout 1 cat "$d" 2>/dev/null | tr -cd '0-9A-Za-z:+ \n.'
echo
"""
_, o, e = c.exec_command(cmd, timeout=15)
print(o.read().decode("utf-8", "replace"))
c.close()
