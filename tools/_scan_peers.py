#!/usr/bin/env python3
import socket
import paramiko

RTU = "192.168.101.230"
BIND = "192.168.101.205"
CMD = r"""
ifconfig eth0:0 192.168.1.232 netmask 255.255.255.0 up >/dev/null 2>&1
echo '=== ping ==='
for ip in 192.168.1.234 192.168.1.233 192.168.1.235; do
  ping -c 1 -W 1 $ip >/dev/null 2>&1 && echo $ip OK || echo $ip FAIL
done
echo '=== port scan ==='
for ip in 192.168.1.234 192.168.1.233 192.168.1.235; do
  echo "-- $ip --"
  for p in 22 23 2222 5002 8889 80 8080 21 3389; do
    if command -v nc >/dev/null 2>&1; then
      nc -zv -w 1 $ip $p >/tmp/nc.out 2>&1 && echo "  $p open" || true
    else
      (echo >/dev/tcp/$ip/$p) >/dev/null 2>&1 && echo "  $p open" || true
    fi
  done
done
echo '=== arp ==='
arp -n 2>/dev/null | grep '192.168.1' || cat /proc/net/arp | head
echo '=== local listen/estab ==='
netstat -tn | grep -E '5002|192.168.1' || echo none
"""


def main():
    sock = socket.socket()
    sock.settimeout(15)
    try:
        sock.bind((BIND, 0))
    except OSError:
        pass
    sock.connect((RTU, 22))
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(
        RTU,
        username="root",
        password="htnice",
        sock=sock,
        allow_agent=False,
        look_for_keys=False,
    )
    _, out, err = c.exec_command(CMD, timeout=60)
    print(out.read().decode("utf-8", "replace"))
    e = err.read().decode("utf-8", "replace")
    if e.strip():
        print("ERR", e[:1000])
    c.close()


if __name__ == "__main__":
    main()
