# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Run SWITCH.EFI in a CPU emulator with a fake firmware and check every decision."""
import os, struct, sys
import pefile; from unicorn import *; from unicorn.arm64_const import *   # pip install pefile unicorn
raw = open("out/SWITCH.EFI", "rb").read(); pe = pefile.PE(data=raw)
IMG, STK, MEM, TRAP = 0x10000000, 0x20000000, 0x30000000, 0x40000000
image = pe.get_memory_mapped_image(); X = [UC_ARM64_REG_X0, UC_ARM64_REG_X1, UC_ARM64_REG_X2, UC_ARM64_REG_X3, UC_ARM64_REG_X4, UC_ARM64_REG_X5]
PATH = bytes.fromhex("0104140011111111222222223333333344444444") + bytes.fromhex("04012a00") + b"\x11" * 38 + bytes.fromhex("7fff0400")
import re
E = os.environ["EDK2"].rstrip("/") + "/"   # an edk2 tree that has QcomModulePkg (the one of gbl_root_canoe)
DEC = open(E + "MdePkg/MdePkg.dec", encoding="utf-8").read() + open(E + "QcomModulePkg/QcomModulePkg.dec", encoding="utf-8").read()
def guid(name):   # taken from the UEFI sources, not from switch.c
    v = [int(x, 16) for x in re.findall(r"0x([0-9a-fA-F]+)", re.search(r"^\s*" + name + r"\s*=\s*(\{[^}]*\}\s*\}|\{[^}]*\})", DEC, re.M)[1])]
    assert len(v) == 11, name; return struct.pack("<IHH8B", *v)
GUIDS = {guid("gEfiLoadedImageProtocolGuid"): "loaded", guid("gEfiDevicePathProtocolGuid"): "path", guid("gEfiResetReasonProtocolGuid"): "rst", guid("gChargerExProtocolGuid"): "chg"}
def run(reason=0, off=0, opt=None, rst=True, chg=True, get=0, chgst=0, load=0, start=0, pathok=True):
    u = Uc(UC_ARCH_ARM64, UC_MODE_ARM); log = []; out = []
    u.mem_map(IMG, 0x10000); u.mem_write(IMG, image); u.mem_map(STK, 0x10000); u.mem_map(MEM, 0x20000); u.mem_map(TRAP, 0x1000, UC_PROT_READ | UC_PROT_EXEC)
    names = ["AllocatePool","FreePool","HandleProtocol","LoadImage","StartImage","Stall","LocateProtocol","Output","Get","Clear","IsOff","EXIT","BAD"]; A = {n: TRAP + 16 * i for i, n in enumerate(names)}
    q = lambda a, v: u.mem_write(a, struct.pack("<Q", v)); u.mem_write(MEM, b"\xEE" * 0x20000)
    st, bs, co, li, rp, cp, dp, op, pool = (MEM + 0x1000 * i for i in range(9))
    for i in range(64): q(st + 8 * i, A["BAD"]); q(bs + 8 * i, A["BAD"]); q(co + 8 * i, A["BAD"])
    # offsets are from the UEFI specification, not from switch.c
    q(st + 64, co); q(st + 96, bs); q(co + 8, A["Output"])
    for o, n in ((64,"AllocatePool"),(72,"FreePool"),(152,"HandleProtocol"),(200,"LoadImage"),(208,"StartImage"),(248,"Stall"),(320,"LocateProtocol")): q(bs + o, A[n])
    o8 = (opt or "").encode("utf-16le") + b"\0\0"; u.mem_write(op, o8); u.mem_write(dp, PATH)
    q(li + 24, 0xDE0); u.mem_write(li + 48, struct.pack("<I", len(o8) if opt else 0)); q(li + 56, op if opt else 0)
    q(rp, 0x10002); q(rp + 8, A["Get"]); q(rp + 16, A["Clear"]); q(cp, 0x10003); q(cp + 32, A["IsOff"])
    G = GUIDS
    def hook(u, a, s, d):
        if not TRAP <= a < TRAP + 0x1000: return
        n = names[(a - TRAP) // 16]; x = [u.reg_read(r) for r in X]; r = 0
        assert u.reg_read(UC_ARM64_REG_SP) % 16 == 0
        if n == "EXIT": u.emu_stop(); return
        if n == "Output":
            t = bytes(u.mem_read(x[1], 400)).decode("utf-16le", "ignore").split("\0")[0]; out.append(t); assert x[0] == co
        elif n in ("HandleProtocol", "LocateProtocol"):
            g = G[bytes(u.mem_read(x[1] if n[0] == "H" else x[0], 16))]; v = {"loaded": li, "path": dp if pathok else 0, "rst": rp if rst else 0, "chg": cp if chg else 0}[g]
            if g == "loaded": assert x[0] == 0x5E1F
            if g == "path": assert x[0] == 0xDE0
            r = 0 if v else 0x800000000000000E; v and q(x[2], v)
        elif n == "AllocatePool": assert x[0] == 4 and x[1] < 0x1000; q(x[2], pool)
        elif n == "FreePool": assert x[0] == pool
        elif n == "Get": assert x[0] == rp; u.mem_write(x[1], struct.pack("<I", reason)); r = get
        elif n == "Clear": assert x[0] == rp; log.append("clear")
        elif n == "IsOff": u.mem_write(x[0], bytes([off])); r = chgst
        elif n == "Stall": log.append("wait")
        elif n == "LoadImage":
            f = "\\EFI\\UniXNU\\UniXNU.efi\0".encode("utf-16le"); want = PATH[:-4] + b"\x04\x04" + struct.pack("<H", 4 + len(f)) + f + bytes.fromhex("7fff0400")
            assert bytes(u.mem_read(x[2], len(want))) == want and x[1] == 0x5E1F and x[0] == x[3] == x[4] == 0; q(x[5], 0xBEEF); r = load; log.append("load")
        elif n == "StartImage": assert x[0] == 0xBEEF; log.append("start"); r = start
        else: raise AssertionError("unexpected firmware call " + n)
        for g in range(UC_ARM64_REG_X1, UC_ARM64_REG_X17 + 1): u.reg_write(g, 0xBAD0BAD0BAD0)   # firmware may destroy these
        u.reg_write(X[0], r); u.reg_write(UC_ARM64_REG_PC, u.reg_read(UC_ARM64_REG_LR))
    u.hook_add(UC_HOOK_CODE, hook); sp = STK + 0xF000; u.reg_write(UC_ARM64_REG_SP, sp); u.reg_write(X[0], 0x5E1F); u.reg_write(X[1], st); u.reg_write(UC_ARM64_REG_LR, A["EXIT"])
    keep = [UC_ARM64_REG_X19 + i for i in range(10)]; [u.reg_write(r, 0x1900 + i) for i, r in enumerate(keep)]
    u.emu_start(IMG + pe.OPTIONAL_HEADER.AddressOfEntryPoint, 0, count=200000)
    assert u.reg_read(UC_ARM64_REG_PC) == A["EXIT"] and u.reg_read(UC_ARM64_REG_SP) == sp and [u.reg_read(r) for r in keep] == [0x1900 + i for i in range(10)]
    return log, "".join(out)
bad = 0
def case(name, want, **k):
    global bad; log, text = run(**k); ok = log == want; bad += not ok; print("PASS" if ok else "FAIL", f"{name:<44}", log, "|", " ".join(text.split()))
M, A_ = ["load", "start"], []
case("normal start -> macOS", M); case("normal start, battery driver missing -> macOS", M, chg=False); case("battery state unreadable -> macOS", M, off=1, chgst=1)
C = ["clear", "load", "start"]
case("Android tile (reboot rtc) -> macOS", C, reason=3); case("Android tile, even with charger state set -> macOS", C, reason=3, off=1); case("Android tile, UniXNU.efi missing -> Android", C[:2], reason=3, load=0x800000000000000E)
case("ordinary Android restart -> Android", ["clear"], reason=0x3e); case("macOS button 'switch system' -> Android", ["clear"], reason=0x3e); case("macOS button 'GBL Fastboot' -> Android", ["clear"], reason=0x3d)
case("Android asked for recovery -> Android", A_, reason=1); case("Android asked for bootloader -> Android", A_, reason=2); [case(f"Android special restart {x:#04x} -> Android", A_, reason=x) for x in (4, 5, 6, *range(0x21, 0x2e), 0x3f)]; case("unknown reason -> Android", A_, reason=0x27)
case("charging while off -> Android", A_, off=1); case("reason driver missing -> Android", A_, rst=False); case("reason unreadable -> Android", A_, get=7)
case("UniXNU.efi missing -> Android", ["load"], load=0x800000000000000E); case("UniXNU returns -> Android", M, start=1); case("no device path -> Android", A_, pathok=False)
case("check mode changes nothing", ["wait"], opt="check", reason=0x3e, off=1); case("other text after the name is ignored", M, opt="x")
print("ALL PASS" if not bad else f"{bad} FAILED"); sys.exit(bool(bad))
