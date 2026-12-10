#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Quick 4G/SIM recheck on RTU."""
from _read_rtu_log import try_connect, run


def show(c, cmd, timeout=40, limit=3500):
    print("\n$", cmd[:160].replace("\n", " "), flush=True)
    out, err = run(c, cmd, timeout=timeout)
    text = (out or "") + (err or "")
    print(text[:limit], flush=True)
    return text


def main():
    c, host = try_connect()
    print("=== RTU", host)
    show(c, "date; ls -l /dev/ttyUSB* 2>/dev/null; ifconfig 2>/dev/null | grep -E '^[a-z]|inet '")
    show(c, "ps w | grep -E '[4]g|[q]uectel' || echo none")

    # find AT port
    find = show(
        c,
        r"""
for PORT in /dev/ttyUSB0 /dev/ttyUSB1 /dev/ttyUSB2 /dev/ttyUSB3; do
  [ -c "$PORT" ] || continue
  stty -F "$PORT" 115200 raw -echo 2>/dev/null || true
  timeout 0.3 cat "$PORT" >/dev/null 2>&1 || true
  printf 'AT\r' > "$PORT"
  RESP=$(timeout 1 cat "$PORT" 2>/dev/null | tr -d '\r')
  echo "$PORT => $RESP"
  echo "$RESP" | grep -q OK && echo USE=$PORT && break
done
""",
        timeout=25,
    )
    port = "/dev/ttyUSB2"
    for line in find.splitlines():
        if line.startswith("USE="):
            port = line.split("=", 1)[1].strip()
            break

    show(
        c,
        r"""
PORT='%s'
stty -F "$PORT" 115200 raw -echo 2>/dev/null || true
timeout 0.3 cat "$PORT" >/dev/null 2>&1 || true
for CMD in 'AT+CPIN?' 'AT+CSQ' 'AT+COPS?' 'AT+CGATT?' 'AT+CEREG?' 'AT+CIMI' 'AT+ICCID' 'AT+CGPADDR' 'AT+QNETDEVCTL?'; do
  echo "==$CMD"
  printf '%%s\r' "$CMD" > "$PORT"
  timeout 1.2 cat "$PORT" 2>/dev/null | tr -d '\r'
  echo
done
ifconfig usb0 2>/dev/null | head -12 || echo no_usb0
ping -c 1 -W 2 223.6.6.6 2>&1 | tail -4 || true
"""
        % port,
        timeout=40,
    )
    c.close()


if __name__ == "__main__":
    main()
