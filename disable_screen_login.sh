#!/bin/bash
# 关闭 LCD 上的黑底白字 "htnice login:"（tty1 getty），可选开机自启 Qt。
# 串口调试口 ttyAMA5 保留不动。
# 用法:
#   sudo bash disable_screen_login.sh
#   sudo bash disable_screen_login.sh --enable    # 恢复屏幕登录
#   sudo bash disable_screen_login.sh --no-autostart

set -e
ACTION="${1:---disable}"
AUTOSTART=1
[ "$1" = "--no-autostart" ] && ACTION="--disable" && AUTOSTART=0
[ "$2" = "--no-autostart" ] && AUTOSTART=0

APP_DIR="${APP_DIR:-/work/xunhuan}"
RUN_SH="${APP_DIR}/run_xunhuan.sh"

if [ "$(id -u)" -ne 0 ]; then
  echo "请用 root: sudo bash $0 $*"
  exit 1
fi

disable_tty1() {
  echo "==> stop/disable getty on tty1 (LCD console login)"
  if command -v systemctl >/dev/null 2>&1; then
    systemctl stop getty@tty1.service 2>/dev/null || true
    systemctl stop carlos.getty@tty1.service 2>/dev/null || true
    systemctl disable getty@tty1.service 2>/dev/null || true
    systemctl mask getty@tty1.service 2>/dev/null || true
  fi
  # Upstart (若有)
  if [ -f /etc/init/tty1.conf ]; then
    echo manual > /etc/init/tty1.override
    stop tty1 2>/dev/null || true
  fi
  # SysV / inittab
  if [ -f /etc/inittab ]; then
    cp -a /etc/inittab "/etc/inittab.bak.$(date +%Y%m%d%H%M%S)"
    sed -i -E 's/^(.*tty1.*getty.*)/#\1/' /etc/inittab
  fi
  # 立刻清屏、关光标闪烁（尽量）
  if [ -c /dev/tty1 ]; then
    printf '\033[2J\033[H\033[?25l' > /dev/tty1 2>/dev/null || true
  fi
  [ -w /sys/class/graphics/fbcon/cursor_blink ] && echo 0 > /sys/class/graphics/fbcon/cursor_blink || true
  # 关掉虚拟终端切换到空白（可选）
  chvt 1 2>/dev/null || true
}

enable_tty1() {
  echo "==> restore getty on tty1"
  if command -v systemctl >/dev/null 2>&1; then
    systemctl unmask getty@tty1.service 2>/dev/null || true
    systemctl enable getty@tty1.service 2>/dev/null || true
    systemctl start getty@tty1.service 2>/dev/null || true
  fi
  rm -f /etc/init/tty1.override
  # 去掉 crontab 自启
  TMP=$(mktemp)
  crontab -l 2>/dev/null | grep -v 'run_xunhuan.sh' | grep -v 'xunhuan_gt6606' > "$TMP" || true
  crontab "$TMP"
  rm -f "$TMP"
  echo "已恢复屏幕登录；已去掉 Qt 开机自启。"
}

add_autostart() {
  [ "$AUTOSTART" = "1" ] || return 0
  [ -x "$RUN_SH" ] || {
    echo "WARN: $RUN_SH 不存在，跳过开机自启"
    return 0
  }
  echo "==> crontab @reboot start Qt on linuxfb"
  TMP=$(mktemp)
  crontab -l 2>/dev/null | grep -v 'run_xunhuan.sh' | grep -v 'xunhuan_gt6606' > "$TMP" || true
  # 稍晚于 4g_server，清 tty1 后再起 Qt
  echo "@reboot sleep 8; printf '\\033[2J\\033[H' > /dev/tty1 2>/dev/null; cd ${APP_DIR} && ./run_xunhuan.sh >> ${APP_DIR}/boot_ui.log 2>&1 &" >> "$TMP"
  crontab "$TMP"
  rm -f "$TMP"
  crontab -l | grep -E 'run_xunhuan|4g_server' || true
}

case "$ACTION" in
  --disable|-d|"")
    disable_tty1
    add_autostart
    echo "OK. 屏幕 login 已关。重启后不应再出现 htnice login:"
    echo "串口调试仍可用（ttyAMA5）。恢复: sudo bash $0 --enable"
    ;;
  --enable|-e)
    enable_tty1
    ;;
  *)
    echo "用法: $0 [--disable|--enable] [--no-autostart]"
    exit 1
    ;;
esac
