#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import socket
import select
import time
import paramiko

from _read_rtu_log import try_connect, run


def telnet_cmd(c, ip, cmds, wait=1.2):
    # open nc from RTU to peer:23
    chan = c.get_transport().open_session()
    chan.get_pty()
    chan.exec_command("nc -w 8 %s 23" % ip)
    time.sleep(0.8)
    buf = b""
    end = time.time() + 2.5
    while time.time() < end:
        if chan.recv_ready():
            buf += chan.recv(4096)
        else:
            time.sleep(0.1)
    # login
    if b"login" in buf.lower() or b"Login" in buf:
        chan.send(b"root\n")
        time.sleep(0.5)
        chan.send(b"htnice\n")
        time.sleep(0.8)
    for cmd in cmds:
        chan.send((cmd + "\n").encode())
        time.sleep(wait)
    time.sleep(0.5)
    out = b""
    end = time.time() + 2.0
    while time.time() < end:
        if chan.recv_ready():
            out += chan.recv(8192)
        else:
            time.sleep(0.1)
    try:
        chan.close()
    except Exception:
        pass
    return (buf + out).decode("latin1", "replace")


def main():
    c, h = try_connect()
    print("RTU", h)
    o, _ = run(
        c,
        "grep -a StationID /work/xunhuan/tyls.conf_rtu; "
        "grep -a 20250811 /work/xunhuan/* 2>/dev/null | head",
    )
    print("RTU conf:\n", o)

    for ip, name in (
        ("192.168.1.234", "DRIVE"),
        ("192.168.1.233", "CAR"),
        ("192.168.1.235", "FISH"),
    ):
        print("====", name, ip, "====")
        try:
            text = telnet_cmd(
                c,
                ip,
                [
                    "hostname",
                    "grep -a StationID /tyls.conf* /work/xunhuan/tyls.conf* 2>/dev/null; "
                    "grep -a StationID /tyls.conf_drive /tyls.conf_car /tyls.conf_fish /tyls.conf 2>/dev/null; "
                    "ls /tyls.conf* /work/xunhuan/tyls.conf* 2>/dev/null",
                ],
            )
            # print relevant lines
            for line in text.splitlines():
                if any(
                    k in line
                    for k in (
                        "StationID",
                        "tyls.conf",
                        "HOST",
                        "login",
                        name,
                        "HTNICE",
                    )
                ):
                    print(line)
        except Exception as ex:
            print("fail", ex)

    c.close()


if __name__ == "__main__":
    main()
