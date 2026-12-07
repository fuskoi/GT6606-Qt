#!/bin/bash
# Deploy xunhuan Qt binary + conf + run script to board
set -e

BOARD_IP="${BOARD_IP:-192.168.101.230}"
BOARD_USER="${BOARD_USER:-root}"
BOARD_DIR="${BOARD_DIR:-/work/xunhuan}"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
BIN="${BIN:-$HOME/work/GT6606_xunhuan/xunhuan_gt6606}"
CONF_SRC="${CONF_SRC:-$HOME/work/GT6606_xunhuan/tyls.conf_rtu}"
if [ ! -f "$CONF_SRC" ]; then
  CONF_SRC="$SCRIPT_DIR/tyls.conf_rtu"
fi
if [ ! -f "$CONF_SRC" ]; then
  CONF_SRC="$SCRIPT_DIR/tyls.conf"
fi

if [ ! -f "$BIN" ]; then
  echo "ERROR: binary not found: $BIN"
  echo "Run build_xunhuan_arm.sh first (produces xunhuan_gt6606, NOT xunhuan_drive)."
  exit 1
fi

echo "==> scp RTU+Qt -> ${BOARD_USER}@${BOARD_IP}:${BOARD_DIR}/"
ssh "${BOARD_USER}@${BOARD_IP}" "mkdir -p ${BOARD_DIR}"
scp "$BIN" "${BOARD_USER}@${BOARD_IP}:${BOARD_DIR}/xunhuan_gt6606"
scp "$SCRIPT_DIR/run_xunhuan.sh" "${BOARD_USER}@${BOARD_IP}:${BOARD_DIR}/run_xunhuan.sh"
if [ -f "$CONF_SRC" ]; then
  scp "$CONF_SRC" "${BOARD_USER}@${BOARD_IP}:${BOARD_DIR}/tyls.conf_rtu"
fi
# 板载 4G：可选一并下发；ENABLE_4G=1 时在板上启用拨号
if [ -f "$SCRIPT_DIR/enable_board_4g.sh" ] && [ -f "$SCRIPT_DIR/board_htnice_4g.conf" ]; then
  scp "$SCRIPT_DIR/enable_board_4g.sh" "$SCRIPT_DIR/board_htnice_4g.conf" \
    "${BOARD_USER}@${BOARD_IP}:${BOARD_DIR}/"
  if [ "${ENABLE_4G:-0}" = "1" ]; then
    echo "==> enable onboard 4G dial (4g_server)"
    ssh "${BOARD_USER}@${BOARD_IP}" "bash ${BOARD_DIR}/enable_board_4g.sh ${BOARD_DIR}/board_htnice_4g.conf"
  fi
fi

echo "OK. On board run Qt RTU (do NOT run xunhuan_drive):"
echo "  cd $BOARD_DIR && chmod +x xunhuan_gt6606 run_xunhuan.sh && ./run_xunhuan.sh"
echo "If black screen: QT_QPA_PLATFORM=linuxfb ./run_xunhuan.sh"
echo "First-time 4G: ENABLE_4G=1 bash deploy_xunhuan.sh   OR on board:"
echo "  bash ${BOARD_DIR}/enable_board_4g.sh ${BOARD_DIR}/board_htnice_4g.conf"
