#!/usr/bin/env python3
"""Fix DRIVE /tyls.conf_drive RTU_TCP_IP to 192.168.1.232 and restart app."""
import socket
import time
import paramiko

RTU = "192.168.101.230"
BIND = "192.168.101.205"
DRIVE = "192.168.1.234"


def read_available(chan, seconds=1.0):
    buf = b""
    end = time.time() + seconds
    chan.settimeout(0.3)
    while time.time() < end:
        try:
            chunk = chan.recv(8192)
            if not chunk:
                break
            buf += chunk
        except Exception:
            pass
    return buf


def send_wait(chan, data, wait=0.5):
    chan.send(data)
    return read_available(chan, wait)


def main():
    sock = socket.socket()
    sock.settimeout(15)
    try:
        sock.bind((BIND, 0))
    except OSError:
        pass
    sock.connect((RTU, 22))
    jump = paramiko.SSHClient()
    jump.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    jump.connect(
        RTU,
        username="root",
        password="htnice",
        sock=sock,
        allow_agent=False,
        look_for_keys=False,
    )
    jump.exec_command(
        "ifconfig eth0:0 192.168.1.232 netmask 255.255.255.0 up", timeout=10
    )
    transport = jump.get_transport()
    chan = transport.open_channel("direct-tcpip", (DRIVE, 23), ("127.0.0.1", 0))
    print(read_available(chan, 1.0).decode("utf-8", "replace"))
    send_wait(chan, b"root\n", 0.6)
    out = send_wait(chan, b"htnice\n", 1.0)
    print(out.decode("utf-8", "replace"))

    cmds = [
        "cp /tyls.conf_drive /tyls.conf_drive.bak.$(date +%H%M%S)",
        "sed -i 's/192\\.168\\.0\\.232/192.168.1.232/g' /tyls.conf_drive",
        "sed -i 's/192\\.168\\.0\\.233/192.168.1.233/g' /tyls.conf_drive",
        "sed -i 's/192\\.168\\.0\\.234/192.168.1.234/g' /tyls.conf_drive",
        "sed -i 's/192\\.168\\.0\\.235/192.168.1.235/g' /tyls.conf_drive",
        "echo === after sed ===",
        "grep -E 'RTU_TCP|TCP_SERVER_IP' /tyls.conf_drive",
        "echo === ifconfig ===",
        "ifconfig | grep -E 'eth|inet '",
        "killall xunhuan_drive 2>/dev/null; sleep 1; /xunhuan_drive >/tmp/drive.log 2>&1 &",
        "sleep 2",
        "ps | grep xunhuan_drive | grep -v grep",
        "sleep 3",
        "netstat -tn | grep -E '5002|8889|232|233' || true",
    ]
    all_out = b""
    for c in cmds:
        all_out += send_wait(chan, (c + "\n").encode("utf-8"), 1.2)
    # extra wait for netstat
    all_out += read_available(chan, 4.0)
    print(all_out.decode("utf-8", "replace"))
    send_wait(chan, b"exit\n", 0.5)
    chan.close()

    # check RTU side
    _, o, _ = jump.exec_command(
        "sleep 2; netstat -tn | grep 5002 || echo no_5002_peer; "
        "grep -aE 'rtu_direct|accept|DRIVE|5002' /tmp/xunhuan_ui.log | tail -20",
        timeout=20,
    )
    print("=== RTU side ===")
    print(o.read().decode("utf-8", "replace"))
    jump.close()


if __name__ == "__main__":
    main()
