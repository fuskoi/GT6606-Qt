#!/usr/bin/env python3
"""Push tyls.conf_rtu to board and restart UI."""
import os
import socket
import paramiko

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
HOST = "192.168.101.230"
BIND = "192.168.101.205"
CONF = os.path.join(ROOT, "tyls.conf_rtu")
REMOTE = "/work/xunhuan/tyls.conf_rtu"


def main():
    sock = socket.socket()
    sock.settimeout(15)
    sock.bind((BIND, 0))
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
    sftp = c.open_sftp()
    sftp.put(CONF, REMOTE)
    sftp.close()
    print("PUT", CONF, "->", REMOTE)

    def run(cmd):
        print("$", cmd)
        _, out, err = c.exec_command(cmd, timeout=60)
        print(out.read().decode(errors="replace"), end="")
        e = err.read().decode(errors="replace")
        if e:
            print(e, end="")

    run(
        "grep -E '^(StationID|TCP_SERVER_IP|TCP_SERVER_PORT|TCP_LOCAL_PORT|DTU)' "
        + REMOTE
    )
    run(
        "killall xunhuan_gt6606 2>/dev/null || true; sleep 1; "
        "cd /work/xunhuan && ./run_xunhuan.sh >/tmp/xunhuan_ui.log 2>&1 & "
        "sleep 2; ps aux | grep '[x]unhuan_gt6606'"
    )
    c.close()
    print("ALL DONE")


if __name__ == "__main__":
    main()
