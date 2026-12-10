#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Bring up ECM 4G now and install boot autodial for EC800K + CMIOT."""
import time
from _read_rtu_log import try_connect, run

DIAL_SCRIPT = r"""#!/bin/sh
# Auto dial Quectel EC800K ECM (usb0) with APN from /etc/htnice_4g.conf
APN=CMIOT
if [ -f /etc/htnice_4g.conf ]; then
  v=$(grep -E '^apn_name=' /etc/htnice_4g.conf | head -1 | cut -d= -f2-)
  [ -n "$v" ] && APN=$v
fi

find_port() {
  for p in /dev/ttyUSB1 /dev/ttyUSB2 /dev/ttyUSB0 /dev/ttyUSB3; do
    [ -c "$p" ] || continue
    stty -F "$p" 115200 raw -echo 2>/dev/null || true
    timeout 0.2 cat "$p" >/dev/null 2>&1 || true
    printf 'AT\r' > "$p"
    r=$(timeout 1 cat "$p" 2>/dev/null | tr -d '\r')
    echo "$r" | grep -q OK && { echo "$p"; return 0; }
  done
  return 1
}

sendat() {
  PORT=$1
  CMD=$2
  printf '%s\r' "$CMD" > "$PORT"
  sleep 1
  timeout 2 cat "$PORT" 2>/dev/null | tr -d '\r' >/dev/null
}

# wait modem up to ~60s
PORT=""
i=0
while [ $i -lt 30 ]; do
  PORT=$(find_port) && break
  i=$((i+1))
  sleep 2
done
[ -n "$PORT" ] || { echo "no AT port" >> /tmp/4g_ecm.log; exit 1; }
echo "port=$PORT apn=$APN" >> /tmp/4g_ecm.log

stty -F "$PORT" 115200 raw -echo 2>/dev/null || true
timeout 0.3 cat "$PORT" >/dev/null 2>&1 || true
sendat "$PORT" 'AT'
sendat "$PORT" "AT+CGDCONT=1,\"IP\",\"$APN\""
sendat "$PORT" "AT+QICSGP=1,1,\"$APN\",\"\",\"\",1"
sendat "$PORT" 'AT+COPS=0'

# wait register/attach up to ~90s
i=0
while [ $i -lt 30 ]; do
  printf 'AT+CGATT?\r' > "$PORT"
  sleep 1
  r=$(timeout 2 cat "$PORT" 2>/dev/null | tr -d '\r')
  echo "$r" | grep -q '+CGATT: 1' && break
  i=$((i+1))
  sleep 2
done

sendat "$PORT" 'AT+QNETDEVCTL=1,1,1'
sleep 2
ifconfig usb0 up 2>/dev/null
busybox udhcpc -i usb0 -n -q -t 10 -s /usr/share/udhcpc/default.script >/tmp/4g_udhcpc.log 2>&1 \
  || busybox udhcpc -i usb0 -n -q -t 10 >/tmp/4g_udhcpc.log 2>&1 \
  || true
ifconfig usb0 >> /tmp/4g_ecm.log 2>&1
date >> /tmp/4g_ecm.log
echo done >> /tmp/4g_ecm.log
"""


def show(c, cmd, timeout=60, limit=4000):
    print("\n$", cmd[:160].replace("\n", " "), flush=True)
    out, err = run(c, cmd, timeout=timeout)
    text = (out or "") + (err or "")
    print(text[:limit], flush=True)
    return text


def at(port, cmds, wait=1.2):
    lines = [
        "PORT='%s'" % port,
        'stty -F "$PORT" 115200 raw -echo 2>/dev/null || true',
        'timeout 0.3 cat "$PORT" >/dev/null 2>&1 || true',
    ]
    for cmd in cmds:
        esc = cmd.replace("'", "'\\''")
        lines.append("echo '==%s'" % esc)
        lines.append("printf '%%s\\r' '%s' > \"$PORT\"" % esc)
        lines.append("sleep %.1f" % wait)
        lines.append("timeout 2 cat \"$PORT\" 2>/dev/null | tr -d '\\r'")
        lines.append("echo")
    return "\n".join(lines)


def main():
    c, host = try_connect()
    print("=== RTU", host)

    # install dial script
    # write via base64 to avoid quoting hell
    import base64

    b64 = base64.b64encode(DIAL_SCRIPT.encode("utf-8")).decode("ascii")
    show(
        c,
        "echo '%s' | base64 -d > /usr/sbin/4g_ecm_dial.sh && chmod +x /usr/sbin/4g_ecm_dial.sh && "
        "wc -l /usr/sbin/4g_ecm_dial.sh && head -5 /usr/sbin/4g_ecm_dial.sh" % b64,
        timeout=30,
    )

    # hook rc.local
    show(
        c,
        r"""
if [ -f /etc/rc.local ]; then
  cp -a /etc/rc.local /etc/rc.local.bak.4g 2>/dev/null || true
  grep -q '4g_ecm_dial.sh' /etc/rc.local || sed -i '/^exit 0/i sleep 15; /usr/sbin/4g_ecm_dial.sh >/tmp/4g_ecm_boot.log 2>&1 &' /etc/rc.local
  # if no exit 0, append
  grep -q '4g_ecm_dial.sh' /etc/rc.local || echo -e '\nsleep 15; /usr/sbin/4g_ecm_dial.sh >/tmp/4g_ecm_boot.log 2>&1 &' >> /etc/rc.local
fi
grep -n '4g\|exit' /etc/rc.local | head -40
cat /etc/rc.local
""",
        timeout=30,
    )

    # ensure APN
    show(c, "sed -i 's/^apn_name=.*/apn_name=CMIOT/' /etc/htnice_4g.conf; grep apn_name /etc/htnice_4g.conf")

    # dial now
    port = "/dev/ttyUSB1"
    show(
        c,
        at(
            port,
            [
                'AT+CGDCONT=1,"IP","CMIOT"',
                'AT+QICSGP=1,1,"CMIOT","","",1',
                "AT+QNETDEVCTL=1,1,1",
                "AT+QNETDEVCTL?",
                "AT+CGPADDR",
            ],
            wait=1.5,
        ),
        timeout=40,
    )
    time.sleep(2)
    show(
        c,
        "ifconfig usb0 up; "
        "(busybox udhcpc -i usb0 -n -q -t 8 2>&1 || true) | tail -20; "
        "ifconfig usb0 | head -14; "
        "ping -c 2 -W 3 223.6.6.6 2>&1 | tail -8; "
        "ip route 2>/dev/null | head -10 || route -n | head -10",
        timeout=50,
    )

    # also run installed script once in background for consistency
    show(c, "/usr/sbin/4g_ecm_dial.sh >/tmp/4g_ecm.log 2>&1 & echo started; sleep 12; tail -30 /tmp/4g_ecm.log; ifconfig usb0 | head -12; ping -c 2 -W 3 223.6.6.6 2>&1 | tail -6", timeout=50)

    c.close()


if __name__ == "__main__":
    main()
