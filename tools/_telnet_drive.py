#!/usr/bin/env python3
"""Telnet into DRIVE via RTU jump; dump conf and process list."""
import socket
import time
import paramiko

RTU = "192.168.101.230"
BIND = "192.168.101.205"
DRIVE = "192.168.1.234"


def ensure_alias(jump):
    jump.exec_command(
        "ifconfig eth0:0 192.168.1.232 netmask 255.255.255.0 up", timeout=10
    )


def telnet_session(transport, host, commands, wait=0.4):
    chan = transport.open_channel("direct-tcpip", (host, 23), ("127.0.0.1", 0))
    chan.settimeout(8)
    buf = b""
    deadline = time.time() + 25
    # read banner
    time.sleep(0.5)
    while time.time() < deadline:
        try:
            chunk = chan.recv(4096)
            if not chunk:
                break
            buf += chunk
            if b"login:" in buf.lower() or b"password:" in buf.lower() or b"#" in buf or b"$" in buf:
                break
        except socket.timeout:
            break
    # try login sequences
    sequences = [
        [b"root\n", b"htnice\n"],
        [b"root\n", b"root\n"],
        [b"root\n", b"\n"],
    ]
    logged = False
    for seq in sequences:
        for line in seq:
            chan.send(line)
            time.sleep(wait)
            try:
                while True:
                    chunk = chan.recv(4096)
                    if not chunk:
                        break
                    buf += chunk
            except socket.timeout:
                pass
        if b"#" in buf[-80:] or b"$" in buf[-80:] or b"~" in buf[-80:]:
            logged = True
            break
        # reset by sending newline
        chan.send(b"\n")
        time.sleep(0.2)

    marker = b"\n=====CMD_START=====\n"
    for cmd in commands:
        chan.send(cmd.encode("utf-8") + b"\n")
        time.sleep(0.6)
        try:
            while True:
                chunk = chan.recv(8192)
                if not chunk:
                    break
                buf += chunk
        except socket.timeout:
            pass
    chan.send(b"exit\n")
    time.sleep(0.3)
    try:
        while True:
            chunk = chan.recv(4096)
            if not chunk:
                break
            buf += chunk
    except Exception:
        pass
    try:
        chan.close()
    except Exception:
        pass
    return logged, buf.decode("utf-8", "replace")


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
    ensure_alias(jump)
    print("jump ok, opening telnet to DRIVE...", flush=True)
    cmds = [
        "echo ===HOST===; hostname; ifconfig eth0 | head -4",
        "echo ===PS===; ps | head -40",
        "echo ===CONF===; ls /work 2>/dev/null; ls / 2>/dev/null | head",
        "echo ===FIND===; find /work /home /root -name 'tyls.conf*' 2>/dev/null",
        "echo ===GREP===; grep -H RTU_TCP /work/*/tyls.conf_drive /work/tyls.conf_drive /tyls.conf_drive 2>/dev/null; grep RTU_TCP /work/xunhuan/tyls.conf_drive 2>/dev/null",
        "echo ===CAT===; cat /work/xunhuan/tyls.conf_drive 2>/dev/null | grep -E 'RTU_TCP|TCP_SERVER|Station' ; cat /tyls.conf_drive 2>/dev/null | grep -E 'RTU_TCP|TCP_SERVER|Station'",
        "echo ===NET===; netstat -tn 2>/dev/null | head -30",
    ]
    logged, text = telnet_session(jump.get_transport(), DRIVE, cmds)
    print("logged=", logged)
    print(text[-6000:])
    jump.close()


if __name__ == "__main__":
    main()
