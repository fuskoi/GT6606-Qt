#!/usr/bin/env python3
"""Read IMEI from current RTU 4G module via AT over SSH."""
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
echo '=== devices ==='
ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || echo 'no ttyUSB/ACM'
lsusb 2>/dev/null | head -20 || true
# common htnice helper if present
if command -v atcmd >/dev/null 2>&1; then
  echo '=== atcmd ==='
  atcmd AT+GSN 2>/dev/null || true
  atcmd AT+CGSN 2>/dev/null || true
fi
echo '=== AT IMEI ==='
for d in /dev/ttyUSB0 /dev/ttyUSB1 /dev/ttyUSB2 /dev/ttyUSB3 /dev/ttyUSB4 /dev/ttyUSB5; do
  [ -c "$d" ] || continue
  echo "---- $d ----"
  stty -F "$d" 115200 -echo raw 2>/dev/null || true
  # drain a bit
  timeout 0.2 cat "$d" >/tmp/at_drain 2>/dev/null || true
  printf 'AT\r\n' > "$d"
  sleep 0.2
  printf 'AT+GSN\r\n' > "$d"
  sleep 0.4
  timeout 1 cat "$d" 2>/dev/null | tr -d '\000' | head -c 300
  echo
  printf 'AT+CGSN\r\n' > "$d"
  sleep 0.4
  timeout 1 cat "$d" 2>/dev/null | tr -d '\000' | head -c 300
  echo
done
"""
    _, out, err = c.exec_command(cmd, timeout=40)
    print(out.read().decode("utf-8", "replace"))
    e = err.read().decode("utf-8", "replace")
    if e.strip():
        print("STDERR", e[:1000])
    c.close()


if __name__ == "__main__":
    main()
