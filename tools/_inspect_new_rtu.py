#!/usr/bin/env python3
"""Inspect new RTU at 192.168.1.230."""
import socket
import paramiko

HOST = "192.168.1.232"
BINDS = [None, "192.168.1.204", "192.168.1.202", "192.168.1.205"]


def connect():
    last = None
    for bind in BINDS:
        sock = socket.socket()
        sock.settimeout(8)
        try:
            if bind:
                sock.bind((bind, 0))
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
                timeout=10,
            )
            print("connected via bind", bind)
            return c
        except Exception as ex:
            last = ex
            print("fail bind", bind, ex)
            try:
                sock.close()
            except Exception:
                pass
    raise RuntimeError(last)


def main():
    c = connect()
    cmd = r"""
echo '=== hostname / uname ==='
hostname; uname -a
echo '=== ifconfig ==='
ifconfig 2>/dev/null | grep -E '^[a-z]|inet '
echo '=== fb ==='
ls -l /dev/fb* 2>/dev/null
echo virtual_size=$(cat /sys/class/graphics/fb0/virtual_size 2>/dev/null)
echo name=$(cat /sys/class/graphics/fb0/name 2>/dev/null)
cat /sys/class/graphics/fb0/modes 2>/dev/null | head
fbset 2>/dev/null | head -20
echo '=== touch ==='
ls /dev/input/event* 2>/dev/null
cat /proc/bus/input/devices 2>/dev/null | head -80
echo '=== app dir ==='
ls -la /work/xunhuan 2>/dev/null | head -40
ls -la /work 2>/dev/null | head -20
echo '=== running ==='
ps aux | grep -E 'xunhuan|Qt' | grep -v grep | head
echo '=== qt ==='
ls /usr/local/htnice/Qt-5.8.0 2>/dev/null | head
echo '=== disk ==='
df -h / /work 2>/dev/null
"""
    _, out, err = c.exec_command(cmd, timeout=40)
    print(out.read().decode("utf-8", "replace"))
    e = err.read().decode("utf-8", "replace")
    if e.strip():
        print("STDERR", e[:1000])
    c.close()


if __name__ == "__main__":
    main()
