#!/usr/bin/env python3
"""Read SIM/4G identity from the RTU currently on the lab LAN."""
import socket
import sys
import paramiko

HOST = sys.argv[1] if len(sys.argv) > 1 else "192.168.101.230"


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
echo '=== board ==='
hostname
cat /sys/class/net/eth0/address 2>/dev/null
ifconfig eth0 2>/dev/null | head -2
echo virtual_size=$(cat /sys/class/graphics/fb0/virtual_size 2>/dev/null)
echo '=== ports ==='
ls /dev/ttyUSB* 2>/dev/null
echo '=== SIM ==='
for d in /dev/ttyUSB1 /dev/ttyUSB2 /dev/ttyUSB3; do
  [ -c "$d" ] || continue
  echo "---- $d ----"
  stty -F "$d" 115200 -echo raw 2>/dev/null || true
  timeout 0.2 cat "$d" >/dev/null 2>&1 || true
  for a in 'AT' 'AT+CPIN?' 'AT+QCCID' 'AT+CCID' 'AT+ICCID' 'AT+CIMI' 'AT+COPS?' 'AT+CSQ' 'AT+CGDCONT?' 'ATI'; do
    printf '%s\r\n' "$a" > "$d"
    sleep 0.35
    echo "> $a"
    timeout 0.8 cat "$d" 2>/dev/null | tr -d '\000' | tr -cd '\11\12\15\40-\176' | head -c 240
    echo
  done
done
"""
    _, out, err = c.exec_command(cmd, timeout=50)
    print(out.read().decode("utf-8", "replace"))
    e = err.read().decode("utf-8", "replace")
    if e.strip():
        print("STDERR", e[:600])
    c.close()


if __name__ == "__main__":
    main()
