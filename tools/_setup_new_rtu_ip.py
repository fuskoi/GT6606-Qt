#!/usr/bin/env python3
"""Set new RTU eth0 to office IP 192.168.1.232 (DRIVE peers use RTU_TCP_IP=232)."""
import socket
import time
import paramiko

OLD = "192.168.1.230"
NEW = "192.168.1.232"
MASK = "255.255.255.0"
PASS = "htnice"


def ssh(host):
    sock = socket.socket()
    sock.settimeout(10)
    sock.connect((host, 22))
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(
        host,
        username="root",
        password=PASS,
        sock=sock,
        allow_agent=False,
        look_for_keys=False,
        timeout=10,
    )
    return c


def run(c, cmd, timeout=30):
    print("$", cmd[:180], flush=True)
    _, out, err = c.exec_command(cmd, timeout=timeout)
    o = out.read().decode("utf-8", "replace")
    e = err.read().decode("utf-8", "replace")
    if o:
        print(o, end="" if o.endswith("\n") else "\n")
    if e.strip():
        print("ERR", e[:500])
    return o, e


def main():
    print("=== connect", OLD, flush=True)
    c = ssh(OLD)
    run(c, "ifconfig eth0")
    # Persist: write interfaces snippet + apply now
    script = r"""
set -e
IP='%s'
MASK='%s'
mkdir -p /work/xunhuan
cat > /work/xunhuan/set_eth0_office.sh <<EOF
#!/bin/sh
ifconfig eth0 $IP netmask $MASK up
EOF
chmod +x /work/xunhuan/set_eth0_office.sh

# try common persistence points
if [ -f /etc/network/interfaces ]; then
  cp -a /etc/network/interfaces /etc/network/interfaces.bak.rtu || true
  cat > /etc/network/interfaces <<EOF
auto lo
iface lo inet loopback

auto eth0
iface eth0 inet static
    address $IP
    netmask $MASK
EOF
fi

# crontab @reboot ensure
(crontab -l 2>/dev/null | grep -v set_eth0_office; echo "@reboot /work/xunhuan/set_eth0_office.sh") | crontab -

# apply now (SSH may drop)
ifconfig eth0 "$IP" netmask "$MASK" up
echo APPLIED
ifconfig eth0 | head -6
""" % (
        NEW,
        MASK,
    )
    # apply in background so we get output before link drops
    chan = c.get_transport().open_session()
    chan.exec_command(script)
    time.sleep(1.5)
    try:
        print(chan.recv(4096).decode("utf-8", "replace"))
    except Exception:
        pass
    try:
        c.close()
    except Exception:
        pass

    print("=== wait reconnect", NEW, flush=True)
    time.sleep(2)
    for i in range(15):
        try:
            c2 = ssh(NEW)
            run(c2, "ifconfig eth0 | head -6; hostname; ls /work/xunhuan")
            c2.close()
            print("IP OK", NEW, flush=True)
            return 0
        except Exception as ex:
            print("retry", i, ex, flush=True)
            time.sleep(1)
    print("FAIL reconnect", NEW)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
