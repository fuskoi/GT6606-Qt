#!/usr/bin/env python3
import socket
import paramiko

RTU = "192.168.101.230"
BIND = "192.168.101.205"
DRIVE = "192.168.1.234"
CMD = r"""
hostname
ifconfig eth0 2>/dev/null | head -5
echo '=== procs ==='
ps aux | grep -E 'xunhuan|drive' | grep -v grep | head -10
echo '=== conf files ==='
find /work /home /root / -maxdepth 3 -name 'tyls.conf*' 2>/dev/null | head -20
echo '=== RTU_TCP lines ==='
for f in $(find /work /home /root -maxdepth 3 -name 'tyls.conf_drive' 2>/dev/null); do
  echo FILE $f
  grep -E 'RTU_TCP|TCP_SERVER|StationID' "$f" || true
done
# also common path
for f in /work/xunhuan/tyls.conf_drive /work/drive/tyls.conf_drive /tyls.conf_drive; do
  [ -f "$f" ] || continue
  echo FILE $f
  grep -E 'RTU_TCP|TCP_SERVER|StationID' "$f" || true
done
echo '=== netstat ==='
netstat -tn 2>/dev/null | grep -E '5002|232|8889' || echo none
echo '=== try connect RTU 5002 ==='
(nc -zv -w 2 192.168.1.232 5002 2>&1) || true
"""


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
    print("jump ok", flush=True)
    transport = jump.get_transport()
    ok = False
    for pw in ("htnice", "root", "123456"):
        try:
            chan = transport.open_channel(
                "direct-tcpip", (DRIVE, 22), ("127.0.0.1", 0)
            )
            c = paramiko.SSHClient()
            c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
            c.connect(
                DRIVE,
                username="root",
                password=pw,
                sock=chan,
                allow_agent=False,
                look_for_keys=False,
                timeout=10,
            )
            print("DRIVE login ok pw=%r" % pw, flush=True)
            _, out, err = c.exec_command(CMD, timeout=30)
            print(out.read().decode("utf-8", "replace"))
            e = err.read().decode("utf-8", "replace")
            if e.strip():
                print("ERR", e[:1000])
            c.close()
            ok = True
            break
        except Exception as ex:
            print("fail pw=%r %s %s" % (pw, type(ex).__name__, ex), flush=True)
    if not ok:
        print("could not login DRIVE", flush=True)
    jump.close()


if __name__ == "__main__":
    main()
