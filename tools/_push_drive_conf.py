#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Push local tyls.conf_drive to DRIVE via RTU telnet hop, then restart xunhuan_drive."""
import os
import time
from _read_rtu_log import try_connect, run

DRIVE_IP = "192.168.1.234"
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
LOCAL_CONF = os.path.join(ROOT, "tyls.conf_drive")


def telnet_lines(c, ip, lines, pause=0.6):
    chan = c.get_transport().open_session()
    chan.get_pty()
    chan.exec_command("nc -w 20 %s 23" % ip)
    time.sleep(1.0)
    buf = b""

    def pump(seconds=1.0):
        nonlocal buf
        end = time.time() + seconds
        while time.time() < end:
            if chan.recv_ready():
                buf += chan.recv(8192)
            else:
                time.sleep(0.05)

    pump(1.5)
    if b"login" in buf.lower():
        chan.send(b"root\n")
        pump(0.6)
        chan.send(b"htnice\n")
        pump(1.0)
    for line in lines:
        chan.send((line + "\n").encode("ascii", "ignore"))
        pump(pause)
    pump(1.2)
    try:
        chan.close()
    except Exception:
        pass
    return buf.decode("latin1", "replace")


def main():
    with open(LOCAL_CONF, "r", encoding="utf-8", errors="replace") as f:
        content = f.read()
    # strip CR for board
    content = content.replace("\r\n", "\n").replace("\r", "\n")
    # upload via RTU: write temp on RTU then ftp/nc to drive is hard;
    # use heredoc over telnet in chunks via printf base64
    import base64

    b64 = base64.b64encode(content.encode("utf-8")).decode("ascii")
    chunk = 200
    parts = [b64[i : i + chunk] for i in range(0, len(b64), chunk)]

    c, h = try_connect()
    print("RTU", h)
    run(c, "ifconfig eth0:0 192.168.1.232 netmask 255.255.255.0 up >/dev/null 2>&1")

    cmds = [
        "cp -a /tyls.conf_drive /tyls.conf_drive.bak.push || true",
        "rm -f /tmp/tyls.conf_drive.b64 /tmp/tyls.conf_drive.new",
    ]
    for p in parts:
        cmds.append("printf '%s' >> /tmp/tyls.conf_drive.b64" % p)
    cmds += [
        "base64 -d /tmp/tyls.conf_drive.b64 > /tmp/tyls.conf_drive.new",
        "wc -c /tmp/tyls.conf_drive.new",
        "grep -E '^(DC_MOTOR|DC_MOTOR_FISH|DMA_5213|baudrate|StationID)' /tmp/tyls.conf_drive.new",
        "cp /tmp/tyls.conf_drive.new /tyls.conf_drive",
        "killall xunhuan_drive 2>/dev/null; true",
        "sleep 1",
        "if [ -x /work/xunhuan/xunhuan_drive ]; then cd /work/xunhuan && ./xunhuan_drive >/tmp/drive.log 2>&1 & "
        "elif [ -x /xunhuan_drive ]; then /xunhuan_drive >/tmp/drive.log 2>&1 & "
        "elif [ -x /work/xunhuan_drive ]; then /work/xunhuan_drive >/tmp/drive.log 2>&1 & fi",
        "sleep 2",
        "ps w | grep -i xunhuan | grep -v grep | head",
        "grep -E '^(DC_MOTOR|DC_MOTOR_FISH|DMA_5213|StationID)' /tyls.conf_drive",
    ]
    print("=== push+restart (%d b64 chunks) ===" % len(parts))
    text = telnet_lines(c, DRIVE_IP, cmds, pause=0.55)
    for line in text.splitlines():
        low = line.lower()
        if any(
            k in line
            for k in (
                "DC_MOTOR",
                "DMA_5213",
                "StationID",
                "xunhuan",
                "baudrate",
                "bytes",
                "login",
            )
        ) or "error" in low:
            print(line)
    c.close()
    print("DONE")


if __name__ == "__main__":
    main()
