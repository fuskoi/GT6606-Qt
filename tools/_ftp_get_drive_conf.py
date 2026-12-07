#!/usr/bin/env python3
"""From RTU, FTP-pull tyls.conf_drive from DRIVE/CAR/FISH and show RTU_TCP lines."""
import socket
import paramiko

RTU = "192.168.101.230"
BIND = "192.168.101.205"
CMD = r"""
ifconfig eth0:0 192.168.1.232 netmask 255.255.255.0 up >/dev/null 2>&1

fetch_one() {
  ip="$1"
  name="$2"
  echo "==== $name $ip ===="
  mkdir -p /tmp/peerconf
  rm -f /tmp/peerconf/*
  # try anonymous / root / htnice
  for userpass in "root:htnice" "root:root" "root:123456" "anonymous:" "ftp:ftp"; do
    user="${userpass%%:*}"
    pass="${userpass#*:}"
    echo "FTP try $user@$ip"
    if command -v ftp >/dev/null 2>&1; then
      ftp -n "$ip" <<EOF
quote USER $user
quote PASS $pass
binary
cd /work
cd xunhuan
cd /work/xunhuan
cd /home
cd /root
prompt
ls
mget tyls.conf*
bye
EOF
    elif command -v busybox >/dev/null 2>&1; then
      # busybox ftpget
      for path in tyls.conf_drive tyls.conf_car tyls.conf_fish tyls.conf_rtu /work/tyls.conf_drive /work/xunhuan/tyls.conf_drive /tyls.conf_drive; do
        busybox ftpget -u "$user" -p "$pass" "$ip" "/tmp/peerconf/$(basename $path).$name" "$path" 2>/dev/null && echo got $path && break
      done
    fi
  done
  ls -la /tmp/peerconf 2>/dev/null
  for f in /tmp/peerconf/*; do
    [ -f "$f" ] || continue
    echo "FILE $f"
    tr -d '\000' < "$f" | grep -E 'RTU_TCP|TCP_SERVER|StationID|MEASURE' || head -c 200 "$f"; echo
  done
}

# prefer curl/wget style via ftp URL if available
pull_curl() {
  ip="$1"; name="$2"
  echo "==== curl-ftp $name $ip ===="
  for userpass in "root:htnice" "root:root" "anonymous:"; do
    for path in /work/xunhuan/tyls.conf_drive /work/tyls.conf_drive /tyls.conf_drive /home/root/tyls.conf_drive \
                /work/xunhuan/tyls.conf_car /work/tyls.conf_car /tyls.conf_car \
                /work/xunhuan/tyls.conf_fish /tyls.conf_fish; do
      out="/tmp/peerconf/${name}_$(basename $path)"
      if command -v curl >/dev/null 2>&1; then
        curl -s --connect-timeout 3 -u "$userpass" "ftp://$ip$path" -o "$out" && [ -s "$out" ] && echo GOT $out && continue
      fi
      if command -v wget >/dev/null 2>&1; then
        wget -q -T 3 -O "$out" "ftp://$userpass@$ip$path" && [ -s "$out" ] && echo GOT $out && continue
      fi
    done
  done
}

mkdir -p /tmp/peerconf
pull_curl 192.168.1.234 drive
pull_curl 192.168.1.233 car
pull_curl 192.168.1.235 fish

# busybox ftpget fallbacks
for ip_name in "192.168.1.234:drive" "192.168.1.233:car" "192.168.1.235:fish"; do
  ip=${ip_name%%:*}; name=${ip_name##*:}
  for userpass in "root:htnice" "root:root" "anonymous:"; do
    user=${userpass%%:*}; pass=${userpass#*:}
    for path in tyls.conf_drive tyls.conf_car tyls.conf_fish /work/xunhuan/tyls.conf_drive /work/tyls.conf_drive /tyls.conf_drive /work/xunhuan/tyls.conf_car /tyls.conf_car; do
      out="/tmp/peerconf/${name}_$(basename $path)"
      [ -s "$out" ] && continue
      if command -v ftpget >/dev/null 2>&1; then
        ftpget -u "$user" -p "$pass" "$ip" "$out" "$path" 2>/dev/null && [ -s "$out" ] && echo ftpget $out
      elif [ -x /bin/busybox ]; then
        busybox ftpget -u "$user" -p "$pass" "$ip" "$out" "$path" 2>/dev/null && [ -s "$out" ] && echo busybox_ftpget $out
      fi
    done
  done
done

echo '=== collected ==='
ls -la /tmp/peerconf
for f in /tmp/peerconf/*; do
  [ -f "$f" ] || continue
  echo "----- $f -----"
  tr -d '\000' < "$f" | grep -nE 'RTU_TCP|TCP_SERVER|StationID|MEASURE_ENGINE' || echo '(no key lines)'
done

echo '=== telnet banner DRIVE ==='
(sleep 1; echo; sleep 1) | nc -w 2 192.168.1.234 23 2>/dev/null | head -c 300; echo
"""


def main():
    sock = socket.socket()
    sock.settimeout(20)
    try:
        sock.bind((BIND, 0))
    except OSError:
        pass
    sock.connect((RTU, 22))
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(
        RTU,
        username="root",
        password="htnice",
        sock=sock,
        allow_agent=False,
        look_for_keys=False,
    )
    _, out, err = c.exec_command(CMD, timeout=90)
    print(out.read().decode("utf-8", "replace"))
    e = err.read().decode("utf-8", "replace")
    if e.strip():
        print("ERR", e[:1500])
    c.close()


if __name__ == "__main__":
    main()
