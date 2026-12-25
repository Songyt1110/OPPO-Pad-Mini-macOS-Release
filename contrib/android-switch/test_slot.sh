#!/system/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Android, root:  sh test_slot.sh check|write|undo
# Adds a second ("next") macOS kernel beside the working one on the macOS boot partition. The stable files are never touched.
# Expected beside this script: kernel-next.macho and its .adt .gpuaddon .trustcache .vroot, toml.old (the boot menu as it is now), toml.new (with the
# test system in it), stable.sha (sha256 of kernel-stable.macho), SHA256SUMS of these files.
W=$(cd "$(dirname "$0")" && pwd); M=$W/esp; P=${OPD_ESP:-/dev/block/by-name/unixnu_esp}; U=$M/EFI/UniXNU
die() { echo "STOP: $*"; sync; umount $M 2>/dev/null; exit 1; }
h() { sha256sum "$1" | cut -c1-64; }
P=$(readlink -f $P); [ -b "$P" ] || die "no unixnu_esp partition"
grep -q "^$P " /proc/mounts && die "already mounted"
mkdir -p $M
mnt() { mount -t vfat -o $1,noatime $P $M || die "mount failed"; }
stable() { for f in "" .adt .gpuaddon .trustcache .vroot; do h $U/Payloads/kernel-stable.macho$f; done; h $U/Payloads/scratch-data.img; [ -f $U/IDENTITY.BIN ] && h $U/IDENTITY.BIN; }
cd $W || die "no files"
sha256sum -c SHA256SUMS >/dev/null 2>&1 || die "pushed files are damaged"
mnt ro; S0=$(stable); [ "$(echo "$S0" | head -1)" = "$(cat stable.sha)" ] || die "the working kernel is not the expected one"
T0=$(h $U/unixnu.toml); echo "stable OK, toml $T0, identity $([ -f $U/IDENTITY.BIN ] && echo present || echo missing), free $(df -k $M | tail -1 | awk '{print int($4/1024)}') MB"
umount $M
case "$1" in
check) echo CHECK-OK; exit 0;;
write)
  [ "$T0" = "$(h toml.old)" ] || [ "$T0" = "$(h toml.new)" ] || die "boot menu file changed since the backup"
  mnt rw   # while the test files are being exchanged, the menu knows only the working system
  cp toml.old $U/unixnu.tmp && sync && [ "$(h $U/unixnu.tmp)" = "$(h toml.old)" ] || die "menu copy failed, nothing changed"
  mv -f $U/unixnu.tmp $U/unixnu.toml; sync
  for f in "" .adt .gpuaddon .trustcache .vroot; do rm -f $U/Payloads/kernel-next.macho$f; done
  [ "$(df -k $M | tail -1 | awk '{print int($4/1024)}')" -gt 170 ] || die "not enough space"
  for f in "" .adt .gpuaddon .trustcache .vroot; do cp kernel-next.macho$f $U/Payloads/kernel-next.macho$f || die "copy failed"; done
  sync; umount $M; echo 3 > /proc/sys/vm/drop_caches; mnt rw
  for f in "" .adt .gpuaddon .trustcache .vroot; do [ "$(h $U/Payloads/kernel-next.macho$f)" = "$(h kernel-next.macho$f)" ] || die "readback differs, menu unchanged"; done
  cp toml.new $U/unixnu.tmp && sync && [ "$(h $U/unixnu.tmp)" = "$(h toml.new)" ] || die "menu copy failed, menu unchanged"
  mv -f $U/unixnu.tmp $U/unixnu.toml; sync;;
undo)
  mnt rw; cp toml.old $U/unixnu.tmp && sync && [ "$(h $U/unixnu.tmp)" = "$(h toml.old)" ] || die "copy failed"
  mv -f $U/unixnu.tmp $U/unixnu.toml; for f in "" .adt .gpuaddon .trustcache .vroot; do rm -f $U/Payloads/kernel-next.macho$f; done; sync;;
*) die "check, write or undo";;
esac
umount $M; echo 3 > /proc/sys/vm/drop_caches; mnt ro
[ "$(stable)" = "$S0" ] && echo "working kernel unchanged" || echo "WARNING: stable files changed"
echo "menu $(h $U/unixnu.toml)"; ls -la $U/Payloads | awk '{print $5,$8}'; umount $M; echo "$1-DONE"
