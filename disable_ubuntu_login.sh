#!/bin/bash
# 关闭 GT660X Ubuntu 图形登录界面（LightDM/GDM 等），留给 linuxfb Qt 全屏。
# 板上执行:  sudo bash disable_ubuntu_login.sh
# 恢复:      sudo bash disable_ubuntu_login.sh --enable

set -e

ACTION="${1:---disable}"

dms="lightdm gdm gdm3 slim lxdm nodm sddm"

stop_dm() {
  for d in $dms; do
    if command -v systemctl >/dev/null 2>&1; then
      systemctl stop "$d" 2>/dev/null || true
    fi
    if [ -x "/etc/init.d/$d" ]; then
      "/etc/init.d/$d" stop 2>/dev/null || true
    fi
    service "$d" stop 2>/dev/null || true
    killall "$d" Xorg 2>/dev/null || true
  done
}

disable_dm() {
  for d in $dms; do
    if command -v systemctl >/dev/null 2>&1; then
      systemctl disable "$d" 2>/dev/null || true
      systemctl mask "$d" 2>/dev/null || true
    fi
    if command -v update-rc.d >/dev/null 2>&1 && [ -e "/etc/init.d/$d" ]; then
      update-rc.d -f "$d" remove 2>/dev/null || true
      update-rc.d "$d" disable 2>/dev/null || true
    fi
    # Upstart (Ubuntu 14.x)
    if [ -f "/etc/init/$d.conf" ]; then
      echo "manual" > "/etc/init/$d.override"
      echo "wrote /etc/init/$d.override"
    fi
  done

  # systemd: 默认进多用户（无图形目标）
  if command -v systemctl >/dev/null 2>&1; then
    systemctl set-default multi-user.target 2>/dev/null || true
  fi

  # SysV: 默认 runlevel 3（若有 inittab）
  if [ -f /etc/inittab ]; then
    cp -a /etc/inittab "/etc/inittab.bak.$(date +%Y%m%d%H%M%S)"
    sed -i 's/^id:[0-9]:initdefault:/id:3:initdefault:/' /etc/inittab
    echo "inittab default runlevel -> 3"
  fi
}

enable_dm() {
  for d in $dms; do
    rm -f "/etc/init/$d.override"
    if command -v systemctl >/dev/null 2>&1; then
      systemctl unmask "$d" 2>/dev/null || true
      systemctl enable "$d" 2>/dev/null || true
    fi
    if command -v update-rc.d >/dev/null 2>&1 && [ -e "/etc/init.d/$d" ]; then
      update-rc.d "$d" defaults 2>/dev/null || true
      update-rc.d "$d" enable 2>/dev/null || true
    fi
  done
  if command -v systemctl >/dev/null 2>&1; then
    systemctl set-default graphical.target 2>/dev/null || true
  fi
  echo "Display managers re-enabled (reboot to see login UI)."
}

if [ "$(id -u)" -ne 0 ]; then
  echo "请用 root 执行: sudo bash $0 $*"
  exit 1
fi

case "$ACTION" in
  --disable|-d|"")
    echo "==> stop display managers now"
    stop_dm
    echo "==> disable on boot"
    disable_dm
    echo "OK. 登录界面已关。重启后不会再进 Ubuntu 图形登录。"
    echo "Qt 应用: cd /work/xunhuan && ./run_xunhuan.sh"
    echo "若要恢复登录界面: sudo bash $0 --enable"
    ;;
  --enable|-e)
    enable_dm
    ;;
  *)
    echo "用法: $0 [--disable|--enable]"
    exit 1
    ;;
esac
