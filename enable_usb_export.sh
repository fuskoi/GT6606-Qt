#!/bin/sh
# U 盘挂载辅助：供流量报表导出使用
# 板端常见路径：/mnt/usb、/media/*、/run/media/root/*
# 应用侧会优先扫描已挂载目录；若未挂载可执行本脚本。

set -e
MNT=${1:-/mnt/usb}
mkdir -p "$MNT"

# 已挂载则直接退出
if grep -q " $MNT " /proc/mounts 2>/dev/null; then
    echo "already mounted: $MNT"
    exit 0
fi

for dev in /dev/sda1 /dev/sdb1 /dev/sdc1 /dev/sda /dev/sdb; do
    if [ -b "$dev" ]; then
        echo "try mount $dev -> $MNT"
        if mount -o rw,sync "$dev" "$MNT" 2>/dev/null; then
            echo "mounted $dev on $MNT"
            df -h "$MNT" || true
            exit 0
        fi
    fi
done

echo "no usb block device found or mount failed"
echo "check: ls -l /dev/sd* ; cat /proc/mounts"
exit 1
