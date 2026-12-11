#!/usr/bin/env python3
"""Sync UI sources to VM, build, fetch binary back to project, deploy to board.

每次编译成功后会把 RTU 二进制拷回工程根目录：
  xunhuan_gt6606.arm
  xunhuan_gt6606          （同内容，便于对照）
"""
import os
import shutil
import socket
import time
import paramiko

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
VM = os.environ.get("VM_IP", "192.168.80.129")
VM_USER = "htnice"
VM_PASS = "htnice"
VM_DIR = "/home/htnice/work/GT6606_xunhuan"
BOARD = os.environ.get("BOARD_IP", "192.168.1.232")
BOARD_USER = "root"
BOARD_PASS = "htnice"
BOARD_DIR = "/work/xunhuan"
BOARD_BIND = os.environ.get("BOARD_BIND")  # optional local bind IP
LOCAL_BIN = os.path.join(ROOT, "xunhuan_gt6606.arm")
LOCAL_BIN_ALIAS = os.path.join(ROOT, "xunhuan_gt6606")

SYNC_FILES = [
    "xunhuan_ui/xunhuan_mainwindow.cpp",
    "xunhuan_ui/xunhuan_mainwindow.h",
    "xunhuan_ui/xunhuan_main.cpp",
    "xunhuan_ui/button_beep_filter.cpp",
    "xunhuan_ui/button_beep_filter.h",
    "xunhuan_ui/numeric_keypad.cpp",
    "xunhuan_ui/numeric_keypad.h",
    "xunhuan_ui/section_view.cpp",
    "xunhuan_ui/section_view.h",
    "xunhuan_ui/board_display.cpp",
    "xunhuan_ui/board_display.h",
    "xunhuan_ui/board_geometry.cpp",
    "xunhuan_ui/board_geometry.h",
    "xunhuan_ui/board_buzzer.cpp",
    "xunhuan_ui/board_buzzer.h",
    "xunhuan_ui/screen_idle_filter.cpp",
    "xunhuan_ui/screen_idle_filter.h",
    "xunhuan/xunhuan_ui_bridge.c",
    "xunhuan/xunhuan_ui_bridge.h",
    "xunhuan_gt6606.pro",
    "Include/Common.h",
    "Include/dacai.h",
    "Include/WebSeriver.h",
    "Include/flow_report.h",
    "Include/simple_measure.h",
    "Include/sichuan_ams.h",
    "Source/Sysinit.c",
    "Source/dacai.c",
    "Source/dtudata_proc.c",
    "Source/Relay.c",
    "Source/dma_5213.c",
    "Source/SL651_2014.c",
    "Source/WebSeriver.c",
    "Source/zigbee_Data_proc.c",
    "Source/send_queue.c",
    "Source/flow_report.c",
    "Source/sichuan_ams_report.c",
    "main/main.c",
    "tyls.conf_rtu",
    "build_xunhuan_arm.sh",
    "deploy_xunhuan.sh",
    "run_xunhuan.sh",
    "enable_usb_export.sh",
]


def ssh_connect(host, user, password, bind_ip=None, timeout=15):
    sock = socket.socket()
    sock.settimeout(timeout)
    if bind_ip:
        try:
            sock.bind((bind_ip, 0))
        except OSError:
            pass
    sock.connect((host, 22))
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(
        host,
        username=user,
        password=password,
        sock=sock,
        allow_agent=False,
        look_for_keys=False,
        banner_timeout=30,
        auth_timeout=30,
    )
    return c


def run(c, cmd, timeout=600):
    print("$", cmd[:200], flush=True)
    chan = c.get_transport().open_session()
    chan.settimeout(timeout)
    chan.exec_command(cmd)
    out = b""
    err = b""
    while True:
        if chan.recv_ready():
            chunk = chan.recv(8192)
            out += chunk
            print(chunk.decode(errors="replace"), end="", flush=True)
        if chan.recv_stderr_ready():
            chunk = chan.recv_stderr(8192)
            err += chunk
            print(chunk.decode(errors="replace"), end="", flush=True)
        if chan.exit_status_ready() and not chan.recv_ready() and not chan.recv_stderr_ready():
            break
        time.sleep(0.05)
    code = chan.recv_exit_status()
    print(flush=True)
    return code, out.decode(errors="replace"), err.decode(errors="replace")


def main():
    print("=== connect VM", VM, flush=True)
    vm = ssh_connect(VM, VM_USER, VM_PASS)
    run(vm, "mkdir -p %s/xunhuan_ui %s/xunhuan %s/Source %s/Include %s/main"
        % (VM_DIR, VM_DIR, VM_DIR, VM_DIR, VM_DIR))

    print("=== scp sources", flush=True)
    # paramiko SFTP
    sftp = vm.open_sftp()
    for rel in SYNC_FILES:
        local = os.path.join(ROOT, rel.replace("/", os.sep))
        if not os.path.isfile(local):
            print("SKIP", rel, flush=True)
            continue
        remote = VM_DIR + "/" + rel
        # ensure parent
        remote_dir = os.path.dirname(remote)
        try:
            sftp.stat(remote_dir)
        except IOError:
            run(vm, "mkdir -p '%s'" % remote_dir)
        print("PUT", rel, flush=True)
        sftp.put(local, remote)
    sftp.close()

    print("=== build (qmake+make in place)", flush=True)
    build_cmd = (
        "set -e; "
        "export PATH=\"$PATH:/usr/local/arm/gcc-linaro-arm-linux-gnueabihf-4.8-2014.04_linux/bin\"; "
        "QT_QMAKE=/usr/local/htnice/Qt-5.8.0/bin/qmake; "
        "EPOCH=$(date +%s); "
        "cat > {d}/Include/build_version.h <<EOF\n"
        "#ifndef BUILD_VERSION_H\n"
        "#define BUILD_VERSION_H\n"
        "#define XUNHUAN_APP_VERSION \"RTU-Qt-0.2.0\"\n"
        "#define BUILD_EPOCH $EPOCH\n"
        "#endif\n"
        "EOF\n"
        "cd {d} && \"$QT_QMAKE\" xunhuan_gt6606.pro && make -j2"
    ).format(d=VM_DIR)
    code, out, err = run(vm, build_cmd, timeout=900)
    if code != 0:
        print("BUILD FAILED", code, flush=True)
        vm.close()
        return 1

    remote_bin = VM_DIR + "/xunhuan_gt6606"
    run(vm, "ls -la %s; file %s" % (remote_bin, remote_bin))

    print("=== fetch binary -> project", flush=True)
    sftp = vm.open_sftp()
    tmp = LOCAL_BIN + ".new"
    sftp.get(remote_bin, tmp)
    sftp.close()
    vm.close()
    # 原子替换到工程根目录，并保留一份无后缀副本
    if os.path.isfile(LOCAL_BIN):
        try:
            os.remove(LOCAL_BIN)
        except OSError:
            pass
    os.replace(tmp, LOCAL_BIN)
    shutil.copy2(LOCAL_BIN, LOCAL_BIN_ALIAS)
    size = os.path.getsize(LOCAL_BIN)
    print("copied RTU binary:", LOCAL_BIN, "(%d bytes)" % size, flush=True)
    print("copied RTU binary:", LOCAL_BIN_ALIAS, flush=True)

    print("=== deploy board", BOARD, flush=True)
    board = ssh_connect(BOARD, BOARD_USER, BOARD_PASS, bind_ip=BOARD_BIND)
    run(board, "mkdir -p %s/reports; killall xunhuan_gt6606 2>/dev/null || true" % BOARD_DIR)
    sftp = board.open_sftp()
    sftp.put(LOCAL_BIN, BOARD_DIR + "/xunhuan_gt6606.new")
    sftp.put(os.path.join(ROOT, "tyls.conf_rtu"), BOARD_DIR + "/tyls.conf_rtu")
    sftp.put(os.path.join(ROOT, "run_xunhuan.sh"), BOARD_DIR + "/run_xunhuan.sh")
    usb_sh = os.path.join(ROOT, "enable_usb_export.sh")
    if os.path.isfile(usb_sh):
        sftp.put(usb_sh, BOARD_DIR + "/enable_usb_export.sh")
        sftp.chmod(BOARD_DIR + "/enable_usb_export.sh", 0o755)
    sftp.chmod(BOARD_DIR + "/xunhuan_gt6606.new", 0o755)
    sftp.chmod(BOARD_DIR + "/run_xunhuan.sh", 0o755)
    sftp.close()
    run(
        board,
        "mv -f %s/xunhuan_gt6606.new %s/xunhuan_gt6606; "
        "chmod +x %s/xunhuan_gt6606 %s/run_xunhuan.sh %s/enable_usb_export.sh 2>/dev/null; "
        "ls -la %s/xunhuan_gt6606 %s/reports; "
        "echo virtual_size=$(cat /sys/class/graphics/fb0/virtual_size 2>/dev/null); "
        "cd %s && ./run_xunhuan.sh >/tmp/xunhuan_ui.log 2>&1 & sleep 3; "
        "ps aux | grep '[x]unhuan_gt6606'; "
        "strings %s/xunhuan_gt6606 | grep -E '流量报表|FlowReport|reports' | head -20; "
        "tail -40 /tmp/xunhuan_ui.log 2>/dev/null"
        % (BOARD_DIR, BOARD_DIR, BOARD_DIR, BOARD_DIR, BOARD_DIR, BOARD_DIR, BOARD_DIR, BOARD_DIR, BOARD_DIR),
    )
    board.close()
    print("ALL DONE", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
