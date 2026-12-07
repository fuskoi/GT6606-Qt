#!/usr/bin/env python3
"""Office 4-host bring-up: RTU(Qt) + stock DRIVE/CAR/FISH on 192.168.1.x

IPs:
  RTU   192.168.1.232  (eth0:0 alias; keep 192.168.101.230 for lab SSH)
  CAR   192.168.1.233
  DRIVE 192.168.1.234
  FISH  192.168.1.235
"""
import socket
import sys
import paramiko

HOST = "192.168.101.230"
BIND = "192.168.101.205"
ALT_HOSTS = ["192.168.1.232", "192.168.101.230"]

TARGET_ETH_IP = "192.168.1.232"
TARGET_ETH_MASK = "255.255.255.0"
TARGET_ETH_IF = "eth0"
PEER_IPS = ("192.168.1.234", "192.168.1.233", "192.168.1.235")


def connect(host):
    sock = socket.socket()
    sock.settimeout(12)
    try:
        if host.startswith("192.168.101."):
            try:
                sock.bind((BIND, 0))
            except OSError:
                pass
        sock.connect((host, 22))
    except Exception:
        sock.close()
        raise
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(
        host,
        username="root",
        password="htnice",
        sock=sock,
        allow_agent=False,
        look_for_keys=False,
        timeout=12,
    )
    return c


def run(c, cmd, timeout=40):
    _, out, err = c.exec_command(cmd, timeout=timeout)
    o = out.read().decode("utf-8", "replace")
    e = err.read().decode("utf-8", "replace")
    return o, e


def try_connect():
    last = None
    for h in ALT_HOSTS:
        try:
            print("try ssh", h, flush=True)
            c = connect(h)
            print("connected", h, flush=True)
            return c, h
        except Exception as ex:
            last = ex
            print("  fail:", ex, flush=True)
    raise RuntimeError("cannot ssh RTU: %s" % last)


def cmd_inspect():
    c, host = try_connect()
    o, e = run(
        c,
        r"""
echo '=== date / uptime ==='
date; uptime
echo
echo '=== ifaces ==='
ifconfig 2>/dev/null | grep -E '^[a-z]|inet '
echo
echo '=== tyls ==='
tr -d '\000' < /work/xunhuan/tyls.conf_rtu | grep -E '^(RTU_TCP_|StationID|TCP_MODE|TCP_SERVER|DTU|SICHUAN_)'
echo
echo '=== listen / peers ==='
netstat -tnl 2>/dev/null | grep -E ':5002|:8889' || true
netstat -tn 2>/dev/null | grep -E '5002|8889|192.168.1.(233|234|235)' || echo 'no 1.x peers yet'
echo
ps aux | grep '[x]unhuan_gt6606' || echo 'app not running'
""",
    )
    print(o)
    if e.strip():
        print("ERR", e[:500])
    c.close()
    return host


def cmd_set_eth():
    c, host = try_connect()
    # Drop old 192.168.0.232 alias if present; add 192.168.1.232
    script = r"""
IF='%s'
IP='%s'
MASK='%s'
echo "=== before ==="
ifconfig "$IF" 2>/dev/null | head -8
ifconfig "$IF:0" 2>/dev/null | head -4 || true
# clear previous office alias then set 192.168.1.232
ifconfig "$IF:0" down 2>/dev/null || true
ifconfig "$IF:0" "$IP" netmask "$MASK" up
ip link set "$IF" up 2>/dev/null || true
echo "=== after ==="
ifconfig "$IF" 2>/dev/null | head -6
ifconfig "$IF:0" 2>/dev/null | head -6
mkdir -p /work/xunhuan
cat > /work/xunhuan/set_eth0_office.sh <<'EOF'
#!/bin/sh
# Office 4-host LAN: keep eth0 192.168.101.230, add 192.168.1.232 for DRIVE/CAR/FISH
ifconfig eth0:0 192.168.1.232 netmask 255.255.255.0 up
EOF
chmod +x /work/xunhuan/set_eth0_office.sh
if [ -f /work/xunhuan/run_xunhuan.sh ] && ! grep -q set_eth0_office /work/xunhuan/run_xunhuan.sh; then
  sed -i '1a /work/xunhuan/set_eth0_office.sh >/tmp/set_eth0_office.log 2>&1 || true' /work/xunhuan/run_xunhuan.sh
  echo "hooked set_eth0_office.sh into run_xunhuan.sh"
fi
# refresh hook content even if already hooked
/work/xunhuan/set_eth0_office.sh
echo DONE_SET_ETH
echo '=== ping peers ==='
ping -c 1 -W 1 192.168.1.234 2>&1 | tail -2 || true
ping -c 1 -W 1 192.168.1.233 2>&1 | tail -2 || true
ping -c 1 -W 1 192.168.1.235 2>&1 | tail -2 || true
""" % (
        TARGET_ETH_IF,
        TARGET_ETH_IP,
        TARGET_ETH_MASK,
    )
    o, e = run(c, script, timeout=60)
    print(o)
    if e.strip():
        print("ERR", e[:800])
    c.close()


def cmd_verify_conf():
    c, host = try_connect()
    o, e = run(
        c,
        r"""
CFG=/work/xunhuan/tyls.conf_rtu
tr -d '\000' < "$CFG" > /tmp/tyls.conf_rtu.clean
if grep -qE '^[[:space:]]*RTU_TCP_PORT[[:space:]]*=' /tmp/tyls.conf_rtu.clean; then
  sed -i 's/^[[:space:]]*RTU_TCP_PORT[[:space:]]*=.*/RTU_TCP_PORT = 5002/' /tmp/tyls.conf_rtu.clean
else
  printf '\nRTU_TCP_PORT = 5002\n' >> /tmp/tyls.conf_rtu.clean
fi
# comment should mention 192.168.1.232
sed -i 's/192\.168\.0\.232/192.168.1.232/g' /tmp/tyls.conf_rtu.clean
cp /tmp/tyls.conf_rtu.clean "$CFG"
echo '=== key lines ==='
grep -nE 'RTU_TCP_|StationID|^DTU ' "$CFG"
echo
echo 'DRIVE stock should use RTU_TCP_IP=192.168.1.232 RTU_TCP_PORT=5002'
echo
ifconfig eth0:0 2>/dev/null | head -5
""",
    )
    print(o)
    if e.strip():
        print("ERR", e[:500])
    c.close()


def cmd_smoke():
    c, host = try_connect()
    o, e = run(
        c,
        r"""
echo '=== IPs ==='
ifconfig eth0 2>/dev/null | head -5
ifconfig eth0:0 2>/dev/null | head -5
echo
echo '=== ping peers ==='
for ip in 192.168.1.234 192.168.1.233 192.168.1.235; do
  echo -n "$ip : "
  ping -c 1 -W 1 $ip >/dev/null 2>&1 && echo OK || echo FAIL
done
echo
echo '=== TCP ==='
netstat -tnl 2>/dev/null | grep -E ':5002|:8889' || echo 'no listen'
netstat -tn 2>/dev/null | grep -E '5002|8889|192.168.1.(233|234|235)' || echo 'no established peers'
echo
ps aux | grep '[x]unhuan_gt6606' || echo 'app not running'
grep -aE 'DRIVE|5002|rtu_direct|direct TCP|falling back' /tmp/xunhuan_ui.log 2>/dev/null | tail -n 20
echo
echo 'Expect: DRIVE link after .234 on same switch; no sensors => no real measure data.'
""",
    )
    print(o)
    if e.strip():
        print("ERR", e[:500])
    c.close()


def main():
    if len(sys.argv) < 2:
        print("usage: %s inspect|set-eth|verify-conf|smoke" % sys.argv[0])
        return 2
    op = sys.argv[1]
    {
        "inspect": cmd_inspect,
        "set-eth": cmd_set_eth,
        "verify-conf": cmd_verify_conf,
        "smoke": cmd_smoke,
    }.get(op, lambda: (_ for _ in ()).throw(SystemExit("unknown op")))()
    return 0


if __name__ == "__main__":
    if len(sys.argv) < 2 or sys.argv[1] not in (
        "inspect",
        "set-eth",
        "verify-conf",
        "smoke",
    ):
        print("usage: %s inspect|set-eth|verify-conf|smoke" % sys.argv[0])
        sys.exit(2)
    sys.exit(main())
