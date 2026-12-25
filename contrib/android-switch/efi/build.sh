#!/bin/bash
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Builds out/SWITCH.EFI (same input, same bytes). LLVM_MINGW = the bin folder of an llvm-mingw release (used: 20261215).
set -e; cd "$(dirname "$0")"; T=${LLVM_MINGW:?set LLVM_MINGW to the bin folder of llvm-mingw}; mkdir -p out
"$T/clang" --target=aarch64-w64-windows-gnu -ffreestanding -fshort-wchar -fno-stack-protector -fno-builtin -fno-asynchronous-unwind-tables -mgeneral-regs-only -mno-outline-atomics -Oz -Wall -Wextra -Wno-unused-parameter -c switch.c -o out/switch.o
"$T/ld.lld" -m arm64pe -e efi_main --image-base 0 --dynamicbase --nxcompat --high-entropy-va --section-alignment 4096 --file-alignment 512 --no-insert-timestamp -s -Xlink=-subsystem:efi_application -o out/SWITCH.EFI out/switch.o
cp ENTRIES.CFG out/; (cd out && sha256sum SWITCH.EFI ENTRIES.CFG > SHA256SUMS && cat SHA256SUMS)
