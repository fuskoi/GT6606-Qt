#!/bin/bash
# 在 GT660X 板上启用板载 4G 拨号（4g_server），供 RTU TCP 连平台。
# 用法（板上）:
#   bash enable_board_4g.sh
# 或从 PC:
#   scp enable_board_4g.sh board_htnice_4g.conf root@192.168.101.230:/tmp/
#   ssh root@192.168.101.230 'bash /tmp/enable_board_4g.sh'

set -e

CONF_DST="/etc/htnice_4g.conf"
CONF_SRC="${1:-}"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

if [ -z "$CONF_SRC" ]; then
  for c in \
    "$SCRIPT_DIR/board_htnice_4g.conf" \
    /tmp/board_htnice_4g.conf \
    ./board_htnice_4g.conf
  do
    [ -f "$c" ] && CONF_SRC="$c" && break
  done
fi

if [ ! -f "$CONF_SRC" ]; then
  echo "ERROR: board_htnice_4g.conf not found"
  exit 1
fi

if ! command -v 4g_server >/dev/null 2>&1 && [ ! -x /usr/sbin/4g_server ]; then
  echo "ERROR: 4g_server not found on this board"
  exit 1
fi

echo "==> install $CONF_DST"
cp -a "$CONF_DST" "${CONF_DST}.bak.$(date +%Y%m%d%H%M%S)" 2>/dev/null || true
cp "$CONF_SRC" "$CONF_DST"
chmod 644 "$CONF_DST"

echo "==> enable @reboot 4g_server in root crontab"
TMP_CRON="$(mktemp)"
sudo crontab -l 2>/dev/null | sed '/4g_server/d' > "$TMP_CRON" || true
echo '@reboot sudo 4g_server &' >> "$TMP_CRON"
sudo crontab "$TMP_CRON"
rm -f "$TMP_CRON"

echo "==> start 4g_server now"
killall 4g_server 2>/dev/null || true
sleep 1
if [ -x /usr/sbin/4g_server ]; then
  /usr/sbin/4g_server &
else
  4g_server &
fi
sleep 2

echo "==> status"
ps aux | grep -E '[4]g_server' || echo "WARN: 4g_server not running"
if command -v signal >/dev/null 2>&1; then
  signal || true
fi
echo "OK. Wait dial-up, then: ping -c 2 222.180.168.25 ; ifconfig | grep -A2 ppp"
echo "RTU conf should have DTU=0 and TCP_MODE=client (see tyls.conf_rtu)."
