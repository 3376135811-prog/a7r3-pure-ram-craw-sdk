#!/usr/bin/env python3
"""Boot an Alpine ARMv7 Linux guest under QEMU and run Stage 2 SHM + offline dlopen tests.

Zero risk to any physical Sony A7R3 camera: runs completely in volatile RAM inside
QEMU (`qemu-system-arm -M virt -cpu cortex-a15`), mounts the host repository via
virtio-9p read-only, compiles both pure-POSIX test suites natively inside ARMv7
Linux, runs them, and shuts down cleanly.
"""

from __future__ import annotations

import argparse
import os
import pty
import select
import shutil
import subprocess
import sys
import tarfile
import time
import urllib.request
from pathlib import Path

PASS_MARKER = "=== QEMU_ARMV7_ALL_TESTS_PASSED ==="
FAIL_MARKER = "=== QEMU_ARMV7_TESTS_FAILED ==="


def find_qemu_system_arm() -> str | None:
    """Locate `qemu-system-arm` in PATH or standard macOS Homebrew prefixes."""
    candidates = [
        shutil.which("qemu-system-arm"),
        "/opt/homebrew/bin/qemu-system-arm",
        "/usr/local/bin/qemu-system-arm",
    ]
    for path in candidates:
        if path and os.path.isfile(path) and os.access(path, os.X_OK):
            return path
    return None


def print_install_instructions() -> None:
    """Print copy-paste macOS Homebrew setup steps when QEMU is missing."""
    print(
        "[QEMU ARMv7] 未检测到 `qemu-system-arm`。\n"
        "请先在 macOS 终端安装 Homebrew 与 QEMU：\n"
        "  1) 安装 Homebrew（如未安装）：\n"
        '     /bin/bash -c "$(curl -fsSL https://raw.githubusercontent.com/Homebrew/install/HEAD/install.sh)"\n'
        "  2) 安装 QEMU：\n"
        "     brew install qemu\n"
        "  3) 安装完成后运行：\n"
        "     make qemu-arm-test\n",
        file=sys.stderr,
    )


def ensure_alpine_netboot(cache_dir: Path, alpine_ver: str) -> tuple[Path, Path]:
    """Download official Alpine armv7 `vmlinuz-lts` and `initramfs-lts` if not cached."""
    cache_dir.mkdir(parents=True, exist_ok=True)
    base_url = f"https://dl-cdn.alpinelinux.org/alpine/v{alpine_ver}/releases/armv7/netboot"
    vmlinuz = cache_dir / f"vmlinuz-lts-{alpine_ver}"
    initramfs = cache_dir / f"initramfs-lts-{alpine_ver}"

    for filename, dest in [("vmlinuz-lts", vmlinuz), ("initramfs-lts", initramfs)]:
        if dest.is_file() and dest.stat().st_size > 1024:
            print(f"[QEMU ARMv7] Using cached {dest}")
            continue
        url = f"{base_url}/{filename}"
        tmp = dest.with_suffix(".part")
        print(f"[QEMU ARMv7] Downloading {url} -> {dest}")
        urllib.request.urlretrieve(url, tmp)
        tmp.replace(dest)

    return vmlinuz, initramfs


def read_until_any(
    master_fd: int,
    needles: list[str],
    deadline: float,
    captured: list[str],
    echo: bool = True,
) -> str | None:
    """Read PTY bytes until any needle matches or deadline expires."""
    tail = ""
    while time.monotonic() < deadline:
        wait = min(0.25, max(0.01, deadline - time.monotonic()))
        rlist, _, _ = select.select([master_fd], [], [], wait)
        if not rlist:
            continue
        try:
            chunk = os.read(master_fd, 4096)
        except OSError:
            break
        if not chunk:
            break
        text = chunk.decode("utf-8", errors="replace")
        captured.append(text)
        if echo:
            sys.stdout.write(text)
            sys.stdout.flush()
        tail = (tail + text)[-4096:]
        for needle in needles:
            if needle in tail:
                return needle
    return None


def build_source_tarball(repo_root: Path, dest_tar: Path) -> Path:
    """Pack clean-room C headers, sources, and tests into a 4KB-padded POSIX tarball."""
    dest_tar.parent.mkdir(parents=True, exist_ok=True)
    tmp_tar = dest_tar.with_suffix(".tar.part")
    rel_paths = [
        Path("include"),
        Path("src"),
        Path("tests/stage2_shm_loopback.c"),
        Path("tests/offline_tab7_host.c"),
    ]
    with tarfile.open(tmp_tar, "w", format=tarfile.USTAR_FORMAT) as tf:
        for rel in rel_paths:
            full = repo_root / rel
            if not full.exists():
                raise FileNotFoundError(f"Missing required path for QEMU bundle: {full}")
            tf.add(full, arcname=str(rel))
    size = tmp_tar.stat().st_size
    pad = (4096 - (size % 4096)) % 4096
    if pad:
        with open(tmp_tar, "ab") as f:
            f.write(b"\x00" * pad)
    tmp_tar.replace(dest_tar)
    return dest_tar


def build_guest_command(alpine_ver: str) -> str:
    """Build deterministic one-shot shell script executed inside ARMv7 Linux guest."""
    # `set -eu` guarantees any failure aborts immediately and triggers TESTS_FAILED.
    steps = [
        "set -eu",
        "uname -a",
        "modprobe virtio_blk 2>/dev/null || true",
        "mkdir -p /mnt",
        "tar -xf /dev/vda -C /mnt",
        f"grep -q 'alpine' /etc/apk/repositories || echo 'http://dl-cdn.alpinelinux.org/alpine/v{alpine_ver}/main' > /etc/apk/repositories",
        "apk add --no-cache gcc musl-dev",
        "cc -std=c11 -O2 -Wall -Wextra -Werror -pthread -I/mnt/include /mnt/tests/stage2_shm_loopback.c -o /tmp/stage2_shm_loopback",
        "/tmp/stage2_shm_loopback",
        "cc -std=c11 -O2 -Wall -Wextra -Werror -pthread -fPIC -shared -I/mnt/include /mnt/src/a7r3_craw_recorder.c /mnt/src/a7r3_platform_r3_v310.c /mnt/src/a7r3_tab7_addon.c -o /tmp/liba7r3_tab7_host.so -lm",
        "cc -std=c11 -O2 -Wall -Wextra -Werror -pthread -I/mnt/include /mnt/tests/offline_tab7_host.c -o /tmp/offline_tab7_host -ldl",
        "/tmp/offline_tab7_host /tmp/liba7r3_tab7_host.so",
    ]
    joined = "; ".join(steps)
    return (
        f"sh -c \"{joined}\" && printf '\\n=== QEMU_ARMV7_%s ===\\n' ALL_TESTS_PASSED "
        f"|| printf '\\n=== QEMU_ARMV7_%s ===\\n' TESTS_FAILED; poweroff\n"
    )


def run_qemu_suite(qemu_bin: str, repo_root: Path, alpine_ver: str, timeout_s: int) -> int:
    """Boot Alpine ARMv7 VM, drive serial PTY, run native tests, and shut down."""
    cache_dir = repo_root / "build" / "qemu_arm"
    try:
        vmlinuz, initramfs = ensure_alpine_netboot(cache_dir, alpine_ver)
        src_tar = build_source_tarball(repo_root, cache_dir / "src_bundle.tar")
    except Exception as exc:
        print(f"[QEMU ARMv7] Failed to prepare Alpine/QEMU assets: {exc}", file=sys.stderr)
        return 1

    append_args = (
        f"console=ttyAMA0 ip=dhcp "
        f"alpine_repo=http://dl-cdn.alpinelinux.org/alpine/v{alpine_ver}/main "
        f"modloop=http://dl-cdn.alpinelinux.org/alpine/v{alpine_ver}/releases/armv7/netboot/modloop-lts"
    )
    cmd = [
        qemu_bin,
        "-M", "virt",
        "-cpu", "cortex-a15",
        "-smp", "2",
        "-m", "1024",
        "-nographic",
        "-no-reboot",
        "-kernel", str(vmlinuz),
        "-initrd", str(initramfs),
        "-append", append_args,
        "-netdev", "user,id=net0",
        "-device", "virtio-net-device,netdev=net0",
        "-drive", f"file={src_tar},format=raw,if=none,id=srcdisk,readonly=on",
        "-device", "virtio-blk-device,drive=srcdisk",
    ]

    master_fd, slave_fd = pty.openpty()
    proc = subprocess.Popen(
        cmd,
        stdin=slave_fd,
        stdout=slave_fd,
        stderr=slave_fd,
        close_fds=True,
    )
    os.close(slave_fd)

    captured: list[str] = []
    deadline = time.monotonic() + float(timeout_s)
    passed = False

    try:
        hit = read_until_any(master_fd, ["login:", "Launching emergency recovery shell"], deadline, captured)
        if hit == "Launching emergency recovery shell":
            print("\n[QEMU ARMv7] Guest initramfs dropped into emergency recovery shell.", file=sys.stderr)
            return 1
        if hit != "login:":
            print("\n[QEMU ARMv7] Timed out waiting for guest login prompt.", file=sys.stderr)
            return 1

        os.write(master_fd, b"root\n")
        hit = read_until_any(master_fd, [":~#", "# "], deadline, captured)
        if hit is None:
            print("\n[QEMU ARMv7] Timed out waiting for guest shell prompt.", file=sys.stderr)
            return 1

        guest_cmd = build_guest_command(alpine_ver)
        os.write(master_fd, guest_cmd.encode("utf-8"))

        marker = read_until_any(master_fd, [PASS_MARKER, FAIL_MARKER], deadline, captured)
        if marker == PASS_MARKER:
            passed = True

        # Wait briefly for clean guest poweroff before terminating.
        try:
            proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
    finally:
        try:
            os.close(master_fd)
        except OSError:
            pass
        if proc.poll() is None:
            proc.kill()
            proc.wait()

    print()
    if passed:
        print("[QEMU ARMv7] Native ARMv7 Linux guest tests PASSED!")
        return 0
    print("[QEMU ARMv7] Native ARMv7 Linux guest tests FAILED or timed out.", file=sys.stderr)
    return 1


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Run Stage 2 SHM loopback and offline dlopen host tests inside QEMU ARMv7 Linux."
    )
    parser.add_argument(
        "--check-only",
        action="store_true",
        help="Verify whether qemu-system-arm is installed without booting a VM.",
    )
    parser.add_argument(
        "--alpine-ver",
        default="3.21",
        help="Alpine Linux armv7 minor release branch for netboot (default: 3.21).",
    )
    parser.add_argument(
        "--timeout",
        type=int,
        default=300,
        help="Overall VM boot, compile, and test timeout in seconds (default: 300).",
    )
    args = parser.parse_args()

    qemu_bin = find_qemu_system_arm()
    if not qemu_bin:
        print_install_instructions()
        return 2

    print(f"[QEMU ARMv7] Found emulator: {qemu_bin}")
    if args.check_only:
        return 0

    repo_root = Path(__file__).resolve().parent.parent
    return run_qemu_suite(qemu_bin, repo_root, args.alpine_ver, args.timeout)


if __name__ == "__main__":
    raise SystemExit(main())
