#!/system/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Android, root:  sh install_switch.sh check|install
# Puts SWITCH.EFI and ENTRIES.CFG on the macOS boot partition (unixnu_esp), nothing else. Every other file is compared before and after.
# Expected beside this script: SWITCH.EFI, ENTRIES.CFG, SHA256SUMS (all from efi/out/).
W=$(cd "$(dirname "$0")" && pwd); P=${OPD_ESP:-/dev/block/by-name/unixnu_esp}; M=$W/espmnt; U=EFI/UniXNU
h() { sha256sum "$1" | cut -c1-64; }
die() { echo "STOP: $*"; cd /; sync; umount "$M" 2>/dev/null; exit 1; }
others() { find . -type f ! -path './ENTRIES.CFG' ! -path './EFI/SWITCH/*' -exec sha256sum {} + | sort; }
case "$1" in check|install) ;; *) echo "check or install"; exit 1;; esac
D=$(readlink -f "$P"); [ -b "$D" ] || die "no unixnu_esp partition"
grep -q "^$D " /proc/mounts && die "already mounted"
cd "$W" && sha256sum -c SHA256SUMS >/dev/null 2>&1 || die "the pushed files are damaged"
mkdir -p "$M"; mount -t vfat -o ro "$D" "$M" || die "mount failed"; cd "$M" || die "cd"
[ -f $U/UniXNU.efi ] && [ -f $U/IDENTITY.BIN ] || die "this is not the UniXNU boot partition"
others > "$W/before.txt"; echo "$(wc -l < "$W/before.txt") other files; switch program: $([ -f EFI/SWITCH/SWITCH.EFI ] && h EFI/SWITCH/SWITCH.EFI || echo none)"
[ -f "$W/ENTRIES.before" ] || cp ENTRIES.CFG "$W/ENTRIES.before" || die "no copy of ENTRIES.CFG"
[ "$1" = check ] && { cat ENTRIES.CFG; cd /; umount "$M"; echo CHECK-OK; exit 0; }
cd /; umount "$M"; mount -t vfat -o rw,noatime,sync "$D" "$M" || die "mount failed"; cd "$M" || die "cd"
mkdir -p EFI/SWITCH && cp "$W/SWITCH.EFI" EFI/SWITCH/SWITCH.EFI && sync && [ "$(h EFI/SWITCH/SWITCH.EFI)" = "$(h "$W/SWITCH.EFI")" ] || die "copy failed, boot list unchanged"
cp "$W/ENTRIES.CFG" ENTRIES.CFG || die "boot list: copy failed, put ENTRIES.before back"
sync; cd /; umount "$M" || die "umount failed"; blockdev --flushbufs "$D"
mount -t vfat -o ro "$D" "$M" || die "second mount failed"; cd "$M" || die "cd"
others > "$W/after.txt"; cmp "$W/before.txt" "$W/after.txt" || die "other files have changed"
[ "$(h EFI/SWITCH/SWITCH.EFI)" = "$(h "$W/SWITCH.EFI")" ] && [ "$(h ENTRIES.CFG)" = "$(h "$W/ENTRIES.CFG")" ] || die "the new files read back differently"
cd /; umount "$M"; rmdir "$M"; echo "all other files unchanged, new files read back: INSTALL-OK"
