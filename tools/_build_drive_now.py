#!/usr/bin/env python3
"""Sync native drive tree to VM and force-rebuild xunhuan_drive (clean warnings check)."""
import os
import sys
import time
import paramiko

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
VM = "192.168.80.129"
VM_USER = "htnice"
VM_PASS = "htnice"
VM_DIR = "/home/htnice/work/GT6606_xunhuan_drive_build"
CROSS_BIN = "/usr/local/arm/gcc-linaro-arm-linux-gnueabihf-4.8-2014.04_linux/bin"


def run(c, cmd, timeout=900):
    print("$", cmd[:240], flush=True)
    chan = c.get_transport().open_session()
    chan.settimeout(timeout)
    chan.exec_command(cmd)
    out = b""
    while True:
        if chan.recv_ready():
            chunk = chan.recv(16384)
            out += chunk
            sys.stdout.write(chunk.decode(errors="replace"))
            sys.stdout.flush()
        if chan.recv_stderr_ready():
            chunk = chan.recv_stderr(16384)
            out += chunk
            sys.stdout.write(chunk.decode(errors="replace"))
            sys.stdout.flush()
        if chan.exit_status_ready() and not chan.recv_ready() and not chan.recv_stderr_ready():
            break
        time.sleep(0.05)
    code = chan.recv_exit_status()
    print(flush=True)
    return code, out.decode(errors="replace")


def upload_tree(sftp, local_dir, remote_dir, exts=None):
    try:
        sftp.stat(remote_dir)
    except IOError:
        # mkdir -p via sftp
        parts = remote_dir.strip("/").split("/")
        cur = ""
        for p in parts:
            cur += "/" + p
            try:
                sftp.stat(cur)
            except IOError:
                sftp.mkdir(cur)
    for name in os.listdir(local_dir):
        lp = os.path.join(local_dir, name)
        rp = remote_dir + "/" + name
        if os.path.isdir(lp):
            continue
        if exts and not any(name.endswith(e) for e in exts):
            continue
        print("PUT", os.path.relpath(lp, ROOT), flush=True)
        sftp.put(lp, rp)


def main():
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(VM, username=VM_USER, password=VM_PASS, timeout=15,
              allow_agent=False, look_for_keys=False)

    run(c, f"mkdir -p {VM_DIR}/Include {VM_DIR}/Source {VM_DIR}/main {VM_DIR}/obj {VM_DIR}/xunhuan")
    sftp = c.open_sftp()

    # top makefiles / conf / stubs needed by main.c
    for rel in ["Makefile", "tyls.conf_drive", "xunhuan/XunhuanApp.h"]:
        local = os.path.join(ROOT, rel.replace("/", os.sep))
        sftp.put(local, f"{VM_DIR}/{rel}")
        print("PUT", rel, flush=True)

    upload_tree(sftp, os.path.join(ROOT, "Include"), f"{VM_DIR}/Include", [".h"])
    upload_tree(sftp, os.path.join(ROOT, "Source"), f"{VM_DIR}/Source", [".c", "Makefile"])
    # Source/Makefile
    sm = os.path.join(ROOT, "Source", "Makefile")
    if os.path.isfile(sm):
        sftp.put(sm, f"{VM_DIR}/Source/Makefile")
        print("PUT Source/Makefile", flush=True)
    upload_tree(sftp, os.path.join(ROOT, "main"), f"{VM_DIR}/main", [".c", "Makefile"])
    mm = os.path.join(ROOT, "main", "Makefile")
    if os.path.isfile(mm):
        sftp.put(mm, f"{VM_DIR}/main/Makefile")
        print("PUT main/Makefile", flush=True)
    om = os.path.join(ROOT, "obj", "Makefile")
    if os.path.isfile(om):
        sftp.put(om, f"{VM_DIR}/obj/Makefile")
        print("PUT obj/Makefile", flush=True)
    sftp.close()

    env = f"export PATH={CROSS_BIN}:$PATH"
    code, text = run(
        c,
        f"bash -lc '{env}; cd {VM_DIR} && rm -f obj/*.o xunhuan_drive && make xunhuan_drive 2>&1'",
        timeout=900,
    )

    warns = [ln for ln in text.splitlines() if "warning:" in ln]
    errs = [ln for ln in text.splitlines()
            if ("error:" in ln) or ("multiple definition" in ln) or ln.startswith("collect2:")]
    print(f"\n=== summary: exit={code} warnings={len(warns)} errors={len(errs)}", flush=True)
    for ln in errs[:50]:
        print("ERR", ln, flush=True)
    for ln in warns[:80]:
        print("WARN", ln, flush=True)

    run(c, f"bash -lc '{env}; ls -l {VM_DIR}/xunhuan_drive; file {VM_DIR}/xunhuan_drive'")
    if code == 0:
        sftp = c.open_sftp()
        local_bin = os.path.join(ROOT, "xunhuan_drive")
        print("GET xunhuan_drive", flush=True)
        sftp.get(f"{VM_DIR}/xunhuan_drive", local_bin)
        sftp.close()
        print("local size", os.path.getsize(local_bin), flush=True)
    c.close()
    sys.exit(code)


if __name__ == "__main__":
    main()
