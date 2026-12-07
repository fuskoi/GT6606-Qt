#!/usr/bin/env python3
import socket
import paramiko

for host in ("192.168.1.232", "192.168.101.230"):
    try:
        sock = socket.socket()
        sock.settimeout(8)
        if host.startswith("192.168.101."):
            try:
                sock.bind(("192.168.101.205", 0))
            except OSError:
                pass
        sock.connect((host, 22))
        c = paramiko.SSHClient()
        c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        c.connect(
            host,
            username="root",
            password="htnice",
            sock=sock,
            allow_agent=False,
            look_for_keys=False,
        )
        print("connected", host)
        break
    except Exception as ex:
        print(host, "fail", ex)
        c = None
else:
    raise SystemExit("no ssh")

cmd = r"""
ifconfig eth0:0 192.168.1.232 netmask 255.255.255.0 up >/dev/null 2>&1
echo '=== 5002 ==='
netstat -tn | grep 5002 || echo none
echo
echo '=== app ==='
ps aux | grep '[x]unhuan_gt6606'
echo
echo '=== ui.log drive lines ==='
tr -d '\000' < /tmp/xunhuan_ui.log 2>/dev/null | grep -aE 'DRIVE connected|DRIVE disconnected|direct TCP|falling back' | tail -40
echo
echo '=== log.lg drive lines ==='
tr -d '\000' < /work/xunhuan/log.lg 2>/dev/null | grep -aE 'DRIVE connected|DRIVE disconnected|direct TCP server' | tail -40
"""
_, out, err = c.exec_command(cmd, timeout=30)
print(out.read().decode("utf-8", "replace"))
e = err.read().decode("utf-8", "replace")
if e.strip():
    print("ERR", e[:500])
c.close()
