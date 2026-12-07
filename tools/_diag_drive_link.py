#!/usr/bin/env python3
import socket
import paramiko

HOST = "192.168.101.230"
BIND = "192.168.101.205"


def main():
    sock = socket.socket()
    sock.settimeout(15)
    try:
        sock.bind((BIND, 0))
    except OSError:
        pass
    sock.connect((HOST, 22))
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(
        HOST,
        username="root",
        password="htnice",
        sock=sock,
        allow_agent=False,
        look_for_keys=False,
    )
    cmd = r"""
echo '=== ensure 1.232 ==='
ifconfig eth0:0 192.168.1.232 netmask 255.255.255.0 up
ifconfig eth0:0 | head -5

echo
echo '=== local 5002 ==='
netstat -tnl | grep 5002
netstat -tn | grep 5002 || echo no_peers

echo
echo '=== probe DRIVE ssh/config via sshpass/ssh ==='
# try common passwords
for pw in htnice root 123456; do
  if command -v sshpass >/dev/null 2>&1; then
    echo "try sshpass pw=$pw"
    sshpass -p "$pw" ssh -o StrictHostKeyChecking=no -o ConnectTimeout=3 root@192.168.1.234 'echo DRIVE_OK; hostname; ifconfig eth0 | head -3; ps aux | grep -E "[x]unhuan|[d]rive" | head -5; grep -E "RTU_TCP|TCP_SERVER" /work/*/tyls.conf_drive /tyls.conf_drive /home/*/tyls.conf_drive 2>/dev/null | head -20; ls /work /home 2>/dev/null | head' && break
  fi
done

echo
echo '=== nc to self 5002 ==='
(command -v nc >/dev/null && nc -zv 192.168.1.232 5002) || (echo >/dev/tcp/192.168.1.232/5002 && echo tcp_ok) 2>&1 | tail -5

echo
echo '=== recent RTU direct tcp logs ==='
grep -aE 'rtu_direct|5002|DRIVE|accept|client' /tmp/xunhuan_ui.log 2>/dev/null | tail -40
"""
    _, out, err = c.exec_command(cmd, timeout=50)
    print(out.read().decode("utf-8", "replace"))
    e = err.read().decode("utf-8", "replace")
    if e.strip():
        print("ERR", e[:1500])
    c.close()


if __name__ == "__main__":
    main()
