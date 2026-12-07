#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Set DRIVE StationID to match RTU (20250328) and restart drive app."""
import time
from _read_rtu_log import try_connect, run


NEW_ID = "20250328"
DRIVE_IP = "192.168.1.234"


def telnet_lines(c, ip, lines, pause=0.6):
    chan = c.get_transport().open_session()
    chan.get_pty()
    chan.exec_command("nc -w 15 %s 23" % ip)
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
    pump(1.0)
    try:
        chan.close()
    except Exception:
        pass
    return buf.decode("latin1", "replace")


def main():
    c, h = try_connect()
    print("RTU", h)

    # ensure alias
    run(c, "ifconfig eth0:0 192.168.1.232 netmask 255.255.255.0 up >/dev/null 2>&1")

    print("=== before ===")
    text = telnet_lines(
        c,
        DRIVE_IP,
        ["grep -a '^StationID' /tyls.conf_drive"],
        pause=0.8,
    )
    for line in text.splitlines():
        if "StationID" in line or "login" in line.lower():
            print(line)

    cmds = [
        "cp -a /tyls.conf_drive /tyls.conf_drive.bak.stationid || true",
        "sed -i 's/^StationID.*/StationID =%s/' /tyls.conf_drive" % NEW_ID,
        "grep -a '^StationID' /tyls.conf_drive",
        # restart app if common launch scripts exist
        "killall xunhuan_drive 2>/dev/null; killall drive 2>/dev/null; killall xunhuan 2>/dev/null; true",
        "sleep 1",
        "if [ -x /work/xunhuan/run_xunhuan.sh ]; then /work/xunhuan/run_xunhuan.sh & "
        "elif [ -x /work/run_xunhuan.sh ]; then /work/run_xunhuan.sh & "
        "elif [ -x /run_xunhuan.sh ]; then /run_xunhuan.sh & "
        "elif [ -x /work/xunhuan/xunhuan_drive ]; then /work/xunhuan/xunhuan_drive & "
        "else ls /work/xunhuan 2>/dev/null; ls / 2>/dev/null | head; fi",
        "sleep 2",
        "ps w | grep -i xunhuan | grep -v grep; ps w | grep -i drive | grep -v grep | head",
        "grep -a '^StationID' /tyls.conf_drive",
    ]
    print("=== apply ===")
    text = telnet_lines(c, DRIVE_IP, cmds, pause=0.9)
    # show tail
    print("\n".join(text.splitlines()[-80:]))

    print("=== RTU wait & sample log ===")
    time.sleep(3)
    o, _ = run(
        c,
        "grep -a 'StationID is not equal' /work/xunhuan/log.lg | tail -3; "
        "echo ---; date",
    )
    print(o)
    c.close()
    print("DONE")


if __name__ == "__main__":
    main()
