#!/bin/bash
# 对齐 GT6606-Qt：从 Windows 工程同步到 ~/work 后用 Qt5.8 qmake 交叉编译 RTU+Qt。
#
# 用法（VM）:
#   bash build_xunhuan_arm.sh
# 会自动优先用已挂载的 Windows 源码：
#   /mnt/win/Github/GT6606-xunhuan
#   /mnt/hgfs/.../GT6606-xunhuan
# 也可用: SRC=/path/to/GT6606-xunhuan bash build_xunhuan_arm.sh

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
DST="${DST:-$HOME/work/GT6606_xunhuan}"
QT_QMAKE="${QT_QMAKE:-/usr/local/htnice/Qt-5.8.0/bin/qmake}"
CROSS_BIN="${CROSS_BIN:-/usr/local/arm/gcc-linaro-arm-linux-gnueabihf-4.8-2014.04_linux/bin}"
JOBS="${JOBS:-2}"

pick_src() {
  local c
  for c in \
    "$SRC" \
    "/mnt/win/Github/GT6606-xunhuan" \
    "/mnt/win/Github/GT6606-xunhuan" \
    "/mnt/hgfs/work/Github/GT6606-xunhuan" \
    "/mnt/hgfs/Github/GT6606-xunhuan" \
    "$SCRIPT_DIR"
  do
    [ -n "$c" ] || continue
    if [ -f "$c/xunhuan_gt6606.pro" ]; then
      echo "$c"
      return 0
    fi
  done
  return 1
}

SRC="$(pick_src || true)"
if [ -z "$SRC" ] || [ ! -f "$SRC/xunhuan_gt6606.pro" ]; then
  echo "ERROR: 找不到带 xunhuan_gt6606.pro 的源码目录。"
  echo "build_xunhuan_arm.sh 会从 Windows 挂载同步最新，但当前没有可用挂载/完整工程。"
  echo ""
  echo "任选其一："
  echo "  1) 挂载 Windows 共享后再跑："
  echo "       sudo bash mount_win.sh"
  echo "       ls /mnt/win/Github/GT6606-xunhuan/xunhuan_gt6606.pro"
  echo "       bash build_xunhuan_arm.sh"
  echo "  2) 或 scp 整包到 VM 后指定："
  echo "       SRC=~/GT6606-xunhuan bash ~/GT6606-xunhuan/build_xunhuan_arm.sh"
  echo ""
  echo "注意: 仅有 Makefile 的旧 ~/work/GT6606_xunhuan 只会编出 xunhuan_drive，不是本脚本目标。"
  exit 1
fi

if [ ! -x "$QT_QMAKE" ]; then
  echo "ERROR: qmake not found: $QT_QMAKE"
  exit 1
fi
if [ ! -x "$CROSS_BIN/arm-linux-gnueabihf-gcc" ]; then
  echo "ERROR: cross gcc not found under $CROSS_BIN"
  exit 1
fi

export PATH="$PATH:$CROSS_BIN"

echo "==> SRC(latest)=$SRC"
echo "==> DST(build)=$DST"
echo "==> sync $SRC -> $DST"
mkdir -p "$(dirname "$DST")"
if command -v rsync >/dev/null 2>&1; then
  rsync -a --delete \
    --exclude='.git/' \
    --exclude='docs/' \
    --exclude='obj/' \
    --exclude='xunhuan_drive' \
    --exclude='xunhuan_gt6606' \
    --exclude='moc_*.cpp' \
    --exclude='ui_*.h' \
    --exclude='Makefile' \
    --exclude='*.csv' \
    --exclude='*.lg' \
    --exclude='debug.log' \
    "$SRC/" "$DST/"
else
  rm -rf "$DST"
  mkdir -p "$DST"
  cp -a "$SRC"/. "$DST/"
fi

if [ ! -f "$DST/xunhuan_gt6606.pro" ]; then
  echo "ERROR: sync failed, still no xunhuan_gt6606.pro in $DST"
  exit 1
fi

EPOCH=$(date +%s)
echo "==> stamp build_version epoch=$EPOCH"
cat > "$DST/Include/build_version.h" <<EOF
#ifndef BUILD_VERSION_H
#define BUILD_VERSION_H
#define XUNHUAN_APP_VERSION "RTU-Qt-0.2.0"
#define BUILD_EPOCH ${EPOCH}
#endif
EOF

echo "==> qmake + make (RTU_DEVICE + Qt, target xunhuan_gt6606)"
cd "$DST"
"$QT_QMAKE" xunhuan_gt6606.pro
make -j"$JOBS"

BIN="$DST/xunhuan_gt6606"
if [ ! -f "$BIN" ]; then
  echo "ERROR: binary not produced: $BIN"
  echo "若只看到 xunhuan_drive，说明跑的是旧 Makefile，不是本脚本。"
  exit 1
fi

echo "OK: $BIN (RTU_DEVICE + Qt)"
file "$BIN" 2>/dev/null || true
ls -l "$BIN"

# 拷回 Windows/共享源码目录，方便在资源管理器里看到
if [ -n "$SRC" ] && [ -d "$SRC" ] && [ "$SRC" != "$DST" ]; then
  cp -f "$BIN" "$SRC/xunhuan_gt6606"
  cp -f "$BIN" "$SRC/xunhuan_gt6606.arm"
  echo "Copied to: $SRC/xunhuan_gt6606  and  $SRC/xunhuan_gt6606.arm"
elif [ -d "$DST" ]; then
  cp -f "$BIN" "$DST/xunhuan_gt6606.arm"
  echo "Also: $DST/xunhuan_gt6606.arm"
fi

echo "Deploy: bash $DST/deploy_xunhuan.sh"
echo "Board: cd /work/xunhuan && ./run_xunhuan.sh   # 不要跑 xunhuan_drive"
