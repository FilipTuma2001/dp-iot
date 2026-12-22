# util.py -- log, time, atomic write, safe waiting, breadcrumbs.
# Role: log() with the ring for BLE and the black box hook, tick() (the
#   watchdog + current sample + BLE pass of every wait), nap(), the epoch
#   and ISO time, atomic file writes, the breadcrumb in RTC scratch
#   registers (the step a watchdog reset hit), memory figures, the frozen
#   build info (fwbuild).
# Does not: know the modem or the sensors (it imports on a PC for tests).
# Public: log, tick, nap, TICK, LOG_RING, BB_*, DOING, crumb*, now_*,
#   age_s, epoch_valid, write_atomic, read_file, replace_file, exists,
#   remove, median, mem_*, frozen_info.
# Called by: nearly every module.
import os
import time

# Ring buffer for BLE. None = BLE unused, log() behaves like print.
LOG_RING = [None]

# Called during EVERY wait: current sample, BLE service, watchdog feed.
# app sets it at start; None = plain sleep (fine for tests).
TICK = [None]

# Black box on flash: store.bb_write, installed by app. util does
# not import store. BB_FORCE > 0 = write even when not armed (revive()).
# BB_MODE = the running mode (P/C/B/G): the whole mode incl. sending is
# recorded, not only the armed parts (the last line of an armed part was
# once not the place of the hang).
BB_HOOK = [None]
BB_FORCE = [0]
BB_MODE = [None]

# ---------------- breadcrumbs through a watchdog reset -------------------
# The last step goes to a register the watchdog reset does NOT clear.
# RP2350 datasheet 12.9.7: WATCHDOG_BASE 0x400d8000, SCRATCH0 at +0x0c,
# SCRATCH1 at +0x10, "information persists through soft reset of the
# chip". 5.2.4: the bootrom reads and clears SCRATCH4-7 and uses SCRATCH2/3
# only as parameters of one-shot boot types; pico-sdk watchdog_enable() /
# watchdog_reboot() (MicroPython machine.WDT / machine.reset()) write
# scratch[4..7]. SCRATCH0/1 are used by none of them.
#   SCRATCH0 = mode << 24 | step << 16 | detail (16 bits)
#   SCRATCH1 = CRUMB_MAGIC << 24 | up_s (24 bits) -- power-on gives 0
# Values stay below 2**31 (machine.mem32 reads may come back signed).
CRUMB_ADDR = 0x400d8000 + 0x0c
CRUMB_UP_ADDR = 0x400d8000 + 0x10
CRUMB_MAGIC = 0x5B
MODE_CODES = ("-", "start", "A", "B", "C", "P", "G", "switch", "rescue",
              "idle")
STEP_CODES = ("-", "batch_start", "batch_connect", "qmtopen", "qmtconn",
              "batch_pub", "batch_close", "mqtt_close", "pub_prompt",
              "pub_write", "pub_result", "restore", "cfun", "psm_disable",
              "edrx_disable", "flush", "revive", "boot_up", "psm_point",
              "edrx_point", "enter_state", "module_reboot", "lock",
              # (appended: earlier codes keep their numbers)
              "b_sleep", "calib")
DOING = ["start"]                 # rotation keeps it = STATE["doing"]
CRUMB_RAM = [0, 0]                # last crumb in RAM (a PC has no mem32)


def _mem32():
    try:
        import machine
        return machine.mem32
    except Exception:
        return None


def crumb(step, detail=0):
    """Record the step about to run. Never raises, no flash."""
    try:
        m = MODE_CODES.index(DOING[0]) if DOING[0] in MODE_CODES else 0
        s = STEP_CODES.index(step) if step in STEP_CODES else 0
        code = (m << 24) | (s << 16) | (int(detail) & 0xFFFF)
        up = min(time.ticks_ms() // 1000, 0xFFFFFF)
        CRUMB_RAM[0], CRUMB_RAM[1] = code, up
        mem = _mem32()
        if mem is not None:
            mem[CRUMB_ADDR] = code
            mem[CRUMB_UP_ADDR] = (CRUMB_MAGIC << 24) | up
    except Exception:
        pass


def crumb_decode(code, up_s):
    code &= 0x7FFFFFFF
    m, s = code >> 24, (code >> 16) & 0xFF
    return {"mode": MODE_CODES[m] if m < len(MODE_CODES) else str(m),
            "step": STEP_CODES[s] if s < len(STEP_CODES) else str(s),
            "detail": code & 0xFFFF, "step_code": code, "up_s": up_s}


def crumb_now():
    """The step running now as "mode/step" (where a module restart hit)."""
    d = crumb_decode(CRUMB_RAM[0], 0)
    return "%s/%s" % (d["mode"], d["step"])


def crumb_take():
    """The PREVIOUS run's last crumb, cleared after reading; None when
    there is none (power-on zeroes both registers, no magic)."""
    mem = _mem32()
    if mem is None:
        return None
    try:
        code = mem[CRUMB_ADDR] & 0xFFFFFFFF
        up = mem[CRUMB_UP_ADDR] & 0xFFFFFFFF
        mem[CRUMB_ADDR] = 0
        mem[CRUMB_UP_ADDR] = 0
    except Exception:
        return None
    if (up >> 24) != CRUMB_MAGIC:
        return None
    return crumb_decode(code, up & 0xFFFFFF)


def tick():
    """One service pass; never raises."""
    f = TICK[0]
    if f is None:
        return
    try:
        f()
    except Exception:
        pass


def log(*a):
    """Line to console and (with BLE) to the ring. The ring is bounded."""
    line = "[%d] %s" % (time.ticks_ms() // 1000,
                        " ".join([str(x) for x in a]))
    print(line)
    r = LOG_RING[0]
    if r is not None:
        try:
            r.add(line)
        except Exception:
            pass                       # logging must never break measuring
    h = BB_HOOK[0]
    if h is not None:
        try:
            h(line)
        except Exception:
            pass


def nap(seconds, step_ms=100):
    """The ONLY allowed way to wait longer than a moment: plain sleep
    would starve the watchdog, current sampling and BLE."""
    end = time.ticks_add(time.ticks_ms(), int(seconds * 1000))
    while True:
        left = time.ticks_diff(end, time.ticks_ms())
        if left <= 0:
            return
        time.sleep_ms(left if left < step_ms else step_ms)
        tick()


def now_iso():
    t = time.localtime()
    return "%04d-%02d-%02dT%02d:%02d:%02dZ" % t[:6]


def now_epoch():
    """Seconds; the epoch base differs between MicroPython and CPython,
    only differences are used."""
    try:
        return int(time.time())
    except Exception:
        return 0


# RTC below 2025-01-01 = not set (sync_rtc() did not run yet): the RP2350
# starts in 2021. ONE constant for util, store and the modem (once a
# rescue message sent before the sync stored 2021 + uptime as the last good
# publish -> silence 181 245 357 s after the sync, stage 4 within reach).
EPOCH_VALID = 1735689600


def epoch_valid(t=None):
    """Is t (default: now) an epoch of a synced RTC?"""
    t = now_epoch() if t is None else t
    return bool(t) and t >= EPOCH_VALID


def age_s(stamp, max_s=10 * 365 * 24 * 3600):
    """Age of a stamp in s, or None when it makes no sense: a stamp or a
    clock from an unsynced RTC (a 2021 stamp once gave 5.7 years)."""
    if not stamp or stamp < EPOCH_VALID or not epoch_valid():
        return None
    a = now_epoch() - stamp
    return a if 0 <= a < max_s else None


def mem_free():
    """Free heap in bytes; -1 on CPython."""
    try:
        import gc
        return gc.mem_free()
    except Exception:
        return -1


def mem_free_gc():
    """Free heap AFTER a collection: gc.mem_free() alone is a saw
    tooth of the GC timing, not a measurement (pitfall 100)."""
    try:
        import gc
        gc.collect()
        return gc.mem_free()
    except Exception:
        return -1


def mem_max_blk():
    """The LARGEST block the heap can give now --
    mem_free_gc() is a sum and does not show fragmentation (7.2 kB failed
    at 236 kB free). After gc.collect(), bytearray(n) by halving
    1 B .. 128 kB in 512 B steps (<= 9 tries; the cap used to be 64 kB,
    the frozen build may go above it), freed and collected at the end. -1
    on CPython (no gc.mem_free). Values <= 64 kB compare with the old cap."""
    try:
        import gc
        gc.mem_free
    except (ImportError, AttributeError):
        return -1
    gc.collect()
    lo, hi = 0, 256                       # units of 512 B
    for _i in range(9):
        if lo >= hi:
            break
        mid = (lo + hi + 1) // 2
        try:
            b = bytearray(mid * 512)
            del b
            lo = mid
        except MemoryError:
            hi = mid - 1
    gc.collect()
    return lo * 512


def frozen_info():
    """The frozen build (fwbuild.BUILD of tools/build_fw)
    and the modules a file on the FS SHADOWS (sys.path = ['', '.frozen',
    '/lib'] -> X.py / X.mpy in the FS root wins over a frozen X). None
    without fwbuild (the .mpy setup). {"n", "shadow", "utc", "mp"}."""
    try:
        import fwbuild
    except ImportError:
        return None
    b = getattr(fwbuild, "BUILD", {}) or {}
    src = b.get("src") or {}
    try:
        import os
        files = os.listdir()
    except Exception:
        files = []
    sh = [m for m in sorted(src) if (m + ".py") in files
          or (m + ".mpy") in files]
    return {"n": len(src), "shadow": sh, "utc": b.get("utc"),
            "mp": b.get("mp")}


def median(xs):
    v = sorted(xs)
    n = len(v)
    if not n:
        return None
    return v[n // 2] if n % 2 else (v[n // 2 - 1] + v[n // 2]) / 2.0


def replace_file(tmp, path):
    """MicroPython cannot rename over an existing file, so the target is
    removed first -- but only after the .tmp is complete."""
    try:
        os.remove(path)
    except OSError:
        pass
    os.rename(tmp, path)


def write_atomic(path, data):
    """Write via .tmp + rename; a crash never leaves a half file.
    Exceptions propagate; callers only log them."""
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        f.write(data)
    replace_file(tmp, path)


def read_file(path, default=None):
    try:
        with open(path) as f:
            return f.read().strip()
    except Exception:
        return default


def exists(path):
    try:
        os.stat(path)
        return True
    except OSError:
        return False


def remove(path):
    try:
        os.remove(path)
        return True
    except OSError:
        return False
