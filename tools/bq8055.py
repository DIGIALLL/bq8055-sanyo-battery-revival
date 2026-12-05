#!/usr/bin/env python3
"""bq8055 (SANYO firmware) laptop battery gauge: SMBus toolkit over a CP2112 bridge.

Tested on an Acer AP12F3J pack (TI bq8055, SANYO firmware, 2S2P) with a CP2112-compatible
RP2040 adapter (https://github.com/DIGIALLL/be2works-rp2040). Needs its `tools/cp2112_tool.py`:
set CP2112_TOOL_DIR to that folder (default: ../../be2works-rp2040/tools next to this repo).

Usage:  python bq8055.py [--pins E8] <command> [args]
  scan                       try all adapter pin variants x 3 bus speeds, list answering addresses
  status                     key SBS registers (normal mode)
  monitor [sec]              print registers whenever something changes
  catch [sec]                poll 0x09 every ~7 ms, enter boot ROM on the first ACK
  boot                       enter boot ROM (works once the boot-lock byte 0x50C/0x60C is 00)
  exit                       leave boot ROM (send-byte 0x08), firmware restarts
  dump OUT.bin               read 2 KB DataFlash in boot ROM
  flash IMG.bin [--ff ROWS] [--set OFF=VAL,...] [--exit]
                             boot ROM: global erase, write image (+edits), verify byte by byte.
                             Stays in boot unless --exit and verify is clean.
  sm-dump OUT.bin            read DataFlash in SANYO safe mode ("bad eeprom data" mode)
  sm-write IMG.bin ROW ...   write rows (hex, 0x28..0x3F) from IMG in safe mode, verify each
  sm-restart                 restart firmware from safe mode (0x49 <- 0x0502)

--pins: adapter pin variant as hex (E0+n, see cp2112_tool.describe_variant). Default E5.
DANGER: never write program flash. Static DataFlash 0x000-0x4FF is checksummed.
"""
import os, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.environ.get("CP2112_TOOL_DIR",
                                  os.path.join(HERE, "..", "..", "be2works-rp2040", "tools")))
import cp2112_tool as t  # noqa: E402

A = 0x0B            # gauge 7-bit address
DF = 0x4000         # DataFlash base in both boot ROM and safe mode
d = None


# ---------- low level ----------
def pec(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def wr(body):
    """Raw SMBus write with PEC appended. body = [addr<<1, cmd, data...]"""
    f = body + [pec(body)]
    d.send(0x14, f[0], len(f) - 1, *f[1:])
    return d.status()


def ok(st):
    return bool(st) and st[1] == 2


def ww(cmd, val):
    return wr([A << 1, cmd, val & 0xFF, (val >> 8) & 0xFF])


def rw(cmd):
    return d.read_word(A, cmd)


def rblock(cmd):
    """Block read, returns raw payload (count byte first) or None."""
    d.send(0x11, A << 1, 0x00, 0x22, 0x01, cmd)
    s = d.status()
    if not s or s[1] != 2:
        return None
    d.send(0x12, 0x00, 0x22)
    r = d.wait(0x13)
    return bytes(r[3:3 + r[2]]) if r else None


def data32(p):
    return p[1:33] if p and len(p) >= 33 and p[0] == 0x20 else None


# ---------- normal mode ----------
REGS = {0x08: "Temp", 0x09: "Volt", 0x0A: "Curr", 0x0D: "RSOC", 0x0F: "RemCap", 0x10: "FCC",
        0x14: "ChgI", 0x15: "ChgV", 0x16: "Status", 0x17: "Cycles", 0x2F: "PackSt",
        0x3E: "Cell2", 0x3F: "Cell1", 0x50: "0x50", 0x51: "Safety", 0x52: "0x52", 0x53: "PF", 0x54: "0x54"}


def regs(keys=REGS):
    return {c: rw(c) for c in keys}


def fmt(r):
    return " ".join(f"{REGS.get(c, hex(c))}={'--' if v is None else f'{v:04X}'}" for c, v in r.items())


def cmd_status():
    r = regs()
    print(fmt(r))
    if r[0x09] == 0x1717:
        print(">>> BOOT ROM")
    elif r[0x09] is None and rw(0x40) == 0x1717:
        print(">>> SANYO SAFE MODE (bad DataFlash) - use sm-write + sm-restart")
    elif r[0x16] is not None:
        s = r[0x16]
        print(f"{r[0x09]} mV, {r[0x0A] if r[0x0A] < 0x8000 else r[0x0A]-0x10000} mA, RSOC {r[0x0D]}%, "
              f"ChgI {r[0x14]} mA / ChgV {r[0x15]} mV, FD={'1' if s & 0x10 else '0'} TCA={'1' if s & 0x4000 else '0'}")


def cmd_monitor(sec=600):
    keys = [0x09, 0x0A, 0x0D, 0x14, 0x15, 0x16, 0x2F, 0x51, 0x53]
    t0, last = time.time(), None
    while time.time() - t0 < sec:
        r = regs(keys)
        k = tuple((c, v) for c, v in r.items() if c not in (0x09, 0x0A))
        if k != last:
            print(f"[{time.time() - t0:7.1f}s] {fmt(r)}", flush=True)
            last = k
        time.sleep(0.3)


def cmd_scan():
    c = d.get_feature(0x06, 13)
    hits = []
    for hz in (100000, 20000, 10000):
        d.set_feature(0x06, *(hz.to_bytes(4, "big") + c[4:]))
        for n in range(12):
            d.set_feature(0x01, 0xE0 + n)
            time.sleep(0.03)
            found = [a for a in range(0x08, 0x78) if d.probe(a)]
            tag = "stuck/all" if len(found) > 20 else (" ".join(f"0x{a:02X}" for a in found) or "-")
            print(f"{hz:6} Hz  var E{n:X} ({t.describe_variant(n)}): {tag}")
            if found and len(found) <= 20:
                hits.append((hz, f"E{n:X}", found))
    d.set_feature(0x06, *c)
    print("HITS:", hits or "none")


# ---------- boot ROM ----------
def in_boot():
    return rw(0x09) == 0x1717


def enter_boot():
    if in_boot():
        return True
    ww(0x71, 0x0214)
    x = rw(0x73)
    if x is None:
        return False
    ww(0x71, (0x10000 - x) & 0xFFFF)   # works only after boot-lock 0x50C/0x60C = 00
    ww(0x70, 0x0517)
    time.sleep(0.3)
    return in_boot()


def boot_read(off):
    ww(0x09, DF + off)
    return data32(rblock(0x0C))


def boot_dump():
    out = bytearray()
    for row in range(64):
        x = boot_read(row * 32)
        if x is None:
            raise RuntimeError(f"read failed at row {row:02X}")
        out += x
    return bytes(out)


def cmd_catch(sec=420):
    t0, n = time.time(), 0
    print(f"polling {sec}s - wake the gauge now")
    while time.time() - t0 < sec:
        n += 1
        v = rw(0x09)
        if v is not None:
            print(f"[{time.time() - t0:6.1f}s] ACK 0x09=0x{v:04X}")
            if v == 0x1717 or enter_boot():
                print(">>> in BOOT ROM")
                return
        if n % 200 == 0:
            d.set_feature(0x01, PINS)   # adapter may autoscan away while the chip is silent
            print(f"[{time.time() - t0:6.1f}s] polls={n}", flush=True)
    print(">>> timeout")


def cmd_flash(img_path, ff=(), sets=(), do_exit=False):
    img = bytearray(open(img_path, "rb").read())
    assert len(img) == 2048
    for r in ff:
        assert 0x28 <= r <= 0x3F, "only dynamic rows 0x28-0x3F may be blanked"
        img[r * 32:r * 32 + 32] = b"\xff" * 32
    for o, v in sets:
        img[o] = v
    img = bytes(img)
    if not enter_boot():
        sys.exit(">>> boot entry failed")
    wr([A << 1, 0x12, 0xDE, 0x83])      # global erase -> all FF
    time.sleep(1.2)
    if boot_read(0) != b"\xff" * 32:
        sys.exit(">>> erase failed (still in boot)")
    for row in range(64):
        blk = img[row * 32:row * 32 + 32]
        if blk != b"\xff" * 32:
            wr([A << 1, 0x10, 0x21, row] + list(blk))   # block write only clears bits
            time.sleep(0.05)
    new = boot_dump()
    diff = [i for i in range(2048) if new[i] != img[i]]
    if diff:
        sys.exit(f">>> MISMATCH at {[hex(i) for i in diff[:10]]} - staying in boot, do NOT exit")
    print("written and verified")
    if do_exit:
        cmd_exit()


def cmd_exit():
    d.send(0x14, A << 1, 0x01, 0x08)    # send-byte 0x08 = run firmware
    d.status()
    for _ in range(10):
        time.sleep(1)
        if rw(0x16) is not None:
            break
    cmd_status()


# ---------- SANYO safe mode ----------
def sm_read(off):
    ww(0x40, DF + off)                  # address pointer
    return data32(rblock(0x43))


def cmd_sm_dump(out):
    buf = bytearray()
    for row in range(64):
        x = None
        for _ in range(3):
            x = sm_read(row * 32)
            if x:
                break
        if not x:
            sys.exit(f"read failed at row {row:02X}")
        buf += x
    open(out, "wb").write(buf)
    print("saved", out, "| dynamic non-FF bytes:", sum(b != 0xFF for b in buf[0x500:]))


def cmd_sm_write(img_path, rows):
    img = open(img_path, "rb").read()
    rows = sorted(rows, key=lambda r: r == 0x30)   # row 0x30 (0x600) last
    for row in rows:
        assert 0x28 <= row <= 0x3F
        blk = img[row * 32:row * 32 + 32]
        st = wr([A << 1, 0x44, 0x21, row] + list(blk))   # [row, 32 bytes]
        time.sleep(0.1)
        good = sm_read(row * 32) == blk
        print(f"row {row:02X} {'ok' if good and ok(st) else 'FAIL'}")
        if not good:
            sys.exit(1)


def cmd_sm_restart():
    ww(0x49, 0x0502)
    time.sleep(3)
    cmd_status()


# ---------- main ----------
def main():
    global d, PINS
    a = sys.argv[1:]
    PINS = 0xE5
    if a[:1] == ["--pins"]:
        PINS = int(a[1], 16)
        a = a[2:]
    if not a:
        print(__doc__)
        return
    d = t.CP2112()
    c = a[0]
    if c != "scan":
        d.set_feature(0x01, PINS)
        time.sleep(0.05)
    if c == "scan": cmd_scan()
    elif c == "status": cmd_status()
    elif c == "monitor": cmd_monitor(float(a[1]) if len(a) > 1 else 600)
    elif c == "catch": cmd_catch(float(a[1]) if len(a) > 1 else 420)
    elif c == "boot": print("boot:", enter_boot())
    elif c == "exit": cmd_exit()
    elif c == "dump":
        if not in_boot():
            sys.exit("enter boot first")
        open(a[1], "wb").write(boot_dump())
        print("saved", a[1])
    elif c == "flash":
        ff, sets = [], []
        for i, x in enumerate(a):
            if x == "--ff":
                ff = [int(r, 16) for r in a[i + 1].split(",")]
            if x == "--set":
                sets = [(int(p.split("=")[0], 16), int(p.split("=")[1], 16)) for p in a[i + 1].split(",")]
        cmd_flash(a[1], ff, sets, "--exit" in a)
    elif c == "sm-dump": cmd_sm_dump(a[1])
    elif c == "sm-write": cmd_sm_write(a[1], [int(r, 16) for r in a[2:]])
    elif c == "sm-restart": cmd_sm_restart()
    else:
        print(__doc__)


if __name__ == "__main__":
    main()
    os._exit(0)   # cp2112_tool keeps a reader thread
