#!/usr/bin/env python3
"""Post-check new RTU after deploy; ensure IP persist + optional no-login."""
import socket
import paramiko

HOST = "192.168.1.232"


def main():
    sock = socket.socket()
    sock.settimeout(10)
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
    cmd = r"""
echo '=== process ==='
ps aux | grep '[x]unhuan_gt6606' || echo NOT_RUNNING
echo '=== ip ==='
ifconfig eth0 | head -4
echo '=== conf head ==='
grep -E '^(StationID|RTU_TCP|TCP_|DTU|MEASURE)' /work/xunhuan/tyls.conf_rtu | head -20
echo '=== log tail ==='
tail -60 /tmp/xunhuan_ui.log 2>/dev/null
echo '=== persist ip ==='
cat /work/xunhuan/set_eth0_office.sh 2>/dev/null
grep -A5 'iface eth0' /etc/network/interfaces 2>/dev/null || true
crontab -l 2>/dev/null | grep -v '^#' || true
# auto-start Qt on reboot if not already
if ! crontab -l 2>/dev/null | grep -q run_xunhuan; then
  (crontab -l 2>/dev/null; echo '@reboot sleep 5; /work/xunhuan/set_eth0_office.sh; cd /work/xunhuan && ./run_xunhuan.sh >/tmp/xunhuan_ui.log 2>&1') | crontab -
  echo ADDED_REBOOT_START
fi
crontab -l 2>/dev/null
"""
    _, out, err = c.exec_command(cmd, timeout=40)
    print(out.read().decode("utf-8", "replace"))
    e = err.read().decode("utf-8", "replace")
    if e.strip():
        print("STDERR", e[:800])
    c.close()


if __name__ == "__main__":
    main()
