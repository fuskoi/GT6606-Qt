#!/bin/bash
# 把 Windows 共享挂到 /mnt/win（对齐以前 QT 工程习惯）。
# Windows 侧需已共享：\\TY\work  -> 内容应能看到 Github/GT6606-xunhuan
#
# 1) 编辑凭据文件（不要提交 git）：
#    cp win-credentials.example ~/win-credentials
#    chmod 600 ~/win-credentials
#    # 填 username= / password= / domain=
#
# 2) 挂载：
#    sudo bash /path/to/mount_win.sh
#    # 或：WIN_HOST=192.168.101.52 SHARE=work sudo -E bash mount_win.sh

set -e

WIN_HOST="${WIN_HOST:-192.168.101.52}"
SHARE="${SHARE:-work}"
MOUNT_POINT="${MOUNT_POINT:-/mnt/win}"
CRED="${CRED:-$HOME/win-credentials}"
VERS="${VERS:-3.0}"
SEC="${SEC:-ntlmssp}"

if [ "$(id -u)" -ne 0 ]; then
  echo "请用 root 执行: sudo bash $0"
  exit 1
fi

# 从调用用户家目录找凭据（sudo 时用 SUDO_USER）
if [ -n "$SUDO_USER" ]; then
  USER_HOME=$(getent passwd "$SUDO_USER" | cut -d: -f6)
  CRED="${CRED_OVERRIDE:-$USER_HOME/win-credentials}"
  MUID=$(id -u "$SUDO_USER")
  MGID=$(id -g "$SUDO_USER")
else
  MUID=0
  MGID=0
fi

if [ ! -f "$CRED" ]; then
  echo "ERROR: missing credentials file: $CRED"
  echo "Create it with:"
  echo "  username=你的Windows用户或微软邮箱"
  echo "  password=账户密码(不是PIN)"
  echo "  domain=TY"
  exit 1
fi

mkdir -p "$MOUNT_POINT"

if mountpoint -q "$MOUNT_POINT"; then
  echo "==> already mounted: $MOUNT_POINT"
  ls "$MOUNT_POINT" | head
  exit 0
fi

echo "==> mount //$WIN_HOST/$SHARE -> $MOUNT_POINT"
mount -t cifs "//${WIN_HOST}/${SHARE}" "$MOUNT_POINT" \
  -o "credentials=${CRED},uid=${MUID},gid=${MGID},iocharset=utf8,vers=${VERS},sec=${SEC},file_mode=0644,dir_mode=0755"

echo "OK. Project should be at: $MOUNT_POINT/Github/GT6606-xunhuan"
ls "$MOUNT_POINT/Github/GT6606-xunhuan" 2>/dev/null | head || ls "$MOUNT_POINT" | head
