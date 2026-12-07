#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import struct
import time
from _read_rtu_log import try_connect, run


def telnet(c, ip, lines, pause=0.8):
    chan = c.get_transport().open_session()
    chan.get_pty(width=160, height=40)
    chan.exec_command("nc -w 20 %s 23" % ip)
    buf = b""

    def pump(sec):
        nonlocal buf
        end = time.time() + sec
        while time.time() < end:
            if chan.recv_ready():
                buf += chan.recv(16384)
            else:
                time.sleep(0.05)

    pump(1.2)
    if b"login" in buf.lower():
        chan.send(b"root\n")
        pump(0.5)
        chan.send(b"htnice\n")
        pump(1.0)
    for line in lines:
        chan.send(line.encode() + b"\n")
        pump(pause)
    pump(1.0)
    try:
        chan.close()
    except Exception:
        pass
    return buf.decode("latin1", "replace")


def main():
    c, h = try_connect()
    run(c, "ifconfig eth0:0 192.168.1.232 netmask 255.255.255.0 up >/dev/null 2>&1")
    text = telnet(
        c,
        "192.168.1.234",
        [
            'grep -a "^StationID" /tyls.conf_drive',
            "ls -la /xunhuan_drive 2>/dev/null",
            "killall xunhuan_drive 2>/dev/null; sleep 1; /xunhuan_drive >/tmp/drive.log 2>&1 &",
            "sleep 2",
            "ps w | grep xunhuan_drive | grep -v grep",
            "echo DONE_RESTART",
        ],
        pause=1.0,
    )
    print(text[-3500:])

    time.sleep(5)
    sftp = c.open_sftp()
    with sftp.file("/work/xunhuan/log.lg", "rb") as f:
        raw = f.read()
    sftp.close()
    head, ring = struct.unpack_from("<II", raw, 0)
    data = raw[8 : 8 + ring]
    chrono = (data[head:] + data[:head]).strip(b"\x00")
    lines = [ln for ln in chrono.decode("utf-8", "replace").splitlines() if ln.strip()]
    print("=== recent related log ===")
    for ln in lines[-40:]:
        if ("StationID" in ln) or ("DRIVE" in ln) or ("connected" in ln.lower()):
            print(ln)
    print("--- tail ---")
    for ln in lines[-10:]:
        print(ln)

    o, _ = run(
        c,
        "netstat -tn 2>/dev/null | grep 5002 || true",
    )
    print("=== :5002 ===")
    print(o)
    c.close()


if __name__ == "__main__":
    main()
