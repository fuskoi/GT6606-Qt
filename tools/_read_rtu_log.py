#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import socket
import struct
import paramiko

ALT_HOSTS = ["192.168.1.232", "192.168.101.230"]
BIND = "192.168.101.205"


def connect(host):
    sock = socket.socket()
    sock.settimeout(12)
    try:
        if host.startswith("192.168.101."):
            try:
                sock.bind((BIND, 0))
            except OSError:
                pass
        sock.connect((host, 22))
    except Exception:
        sock.close()
        raise
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(
        host,
        username="root",
        password="htnice",
        sock=sock,
        allow_agent=False,
        look_for_keys=False,
        timeout=12,
    )
    return c


def try_connect():
    last = None
    for h in ALT_HOSTS:
        try:
            print("try ssh", h, flush=True)
            c = connect(h)
            print("connected", h, flush=True)
            return c, h
        except Exception as ex:
            last = ex
            print("  fail:", ex, flush=True)
    raise RuntimeError("cannot ssh RTU: %s" % last)


def run(c, cmd, timeout=40):
    _, out, err = c.exec_command(cmd, timeout=timeout)
    return (
        out.read().decode("utf-8", "replace"),
        err.read().decode("utf-8", "replace"),
    )


def decode_log_lg(raw):
    if len(raw) < 8:
        return [], "too small"
    head32, size32 = struct.unpack_from("<II", raw, 0)
    head64 = size64 = 0
    if len(raw) >= 16:
        head64, size64 = struct.unpack_from("<QQ", raw, 0)

    if 0 < size32 <= len(raw) - 8 and head32 < max(size32, 1):
        head, ring, hdr = head32, size32, 8
    elif 0 < size64 <= len(raw) - 16 and head64 < max(size64, 1):
        head, ring, hdr = int(head64), int(size64), 16
    else:
        return [], "header weird head32=%s size32=%s head64=%s size64=%s raw=%s" % (
            head32, size32, head64, size64, len(raw)
        )

    data = raw[hdr : hdr + ring]
    if len(data) < ring:
        data = raw[hdr:]
        ring = len(data)
        if head >= ring:
            head = 0
    chrono = data[head:] + data[:head]
    while chrono.startswith(b"\x00"):
        chrono = chrono[1:]
    while chrono.endswith(b"\x00"):
        chrono = chrono[:-1]

    lines = []
    text = chrono.decode("utf-8", "replace")
    if text.count("\ufffd") > len(text) // 4:
        text = chrono.decode("gbk", "replace")
    for line in text.splitlines():
        line = line.strip("\x00")
        if line.strip():
            lines.append(line)
    meta = "raw=%d head=%d ring=%d hdr=%d lines=%d" % (len(raw), head, ring, hdr, len(lines))
    return lines, meta


def main():
    c, host = try_connect()
    print("=== host", host, "===")

    o, _ = run(
        c,
        "date; uptime; echo; ls -la /work/xunhuan/log.lg /work/xunhuan/*.log 2>/dev/null; "
        "echo; ps w 2>/dev/null | grep -i xunhuan | grep -v grep; "
        "echo; (netstat -tn 2>/dev/null || ss -tn) | grep -E '5002|6105|5011|8889' || true",
    )
    print(o)

    sftp = c.open_sftp()
    try:
        with sftp.file("/work/xunhuan/log.lg", "rb") as f:
            raw = f.read()
    except IOError as ex:
        print("cannot open log.lg:", ex)
        raw = b""
    sftp.close()

    print("=== log.lg recent ===")
    lines, meta = decode_log_lg(raw)
    print(meta)
    for line in lines[-120:]:
        print(line)

    print("=== conf peek Station/TCP/Sichuan/DRIVE ===")
    o, _ = run(
        c,
        "grep -E 'StationID|TCP_SERVER|SICHUAN_|RTU_TCP|DTU|Water' /work/xunhuan/tyls.conf_rtu 2>/dev/null | head -40",
    )
    print(o)

    c.close()


if __name__ == "__main__":
    main()
