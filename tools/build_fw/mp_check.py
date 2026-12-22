# mp_check.py -- the node's modules under MicroPython (unix port of the same
# tag as the build), SPEC_fw12_0 kap. 6 bod 3. Runs in the build container:
#
#   micropython mp_check.py /src /bf/mp_vectors.json /work/mpstub
#
# 1. imports EVERY module of /src (app.py without its last line run(), so
#    the node does not start) with fake machine / bluetooth / secrets
#    modules put into sys.modules -- a language difference from CPython
#    (syntax, a missing builtin, a str method) fails here, not on the Pico;
# 2. the modem chain: every method of At .. Gnss is reachable from BG95
#    and is the one of the latest class of the chain that defines it;
#    1 + 2 run twice: with the staged config.py, then (fresh modules) with
#    config.BOARD = "2A" (12.1: the board 2A profile, Power2A in the chain);
# 3. 12.1 D4: LogRingStatic.add() under micropython.heap_lock();
# 4. the pure modules (timers, atparse, plan): the calls recorded under
#    CPython (mp_vectors.py) must give the same results here.
# The LAST line is "mp_check OK: ..." or "mp_check FAILED: ..." (stage.py
# check reads it). No secret is read: secrets is a stub.
import gc
import json
import os
import sys

SRC = sys.argv[1]
VEC = sys.argv[2]
STUB = sys.argv[3]
SKIP = ("config", "boot")      # the FS files: config is imported by others

FAKE_MACHINE = '''
PWRON_RESET = 1
WDT_RESET = 3
_cause = [1]


def reset_cause():
    return _cause[0]


def reset():
    raise SystemExit("machine.reset")


class _Mem(dict):
    def __getitem__(self, k):
        return self.get(k, 0)


mem32 = _Mem()


class Pin:
    IN = 0
    OUT = 1
    OPEN_DRAIN = 2
    PULL_UP = 1
    PULL_DOWN = 2

    def __init__(self, n, mode=None, pull=None, value=None):
        self.n = n
        self.v = 1 if value is None else value

    def value(self, v=None):
        if v is None:
            return self.v
        self.v = v


class UART:
    def __init__(self, *a, **k):
        pass

    def any(self):
        return 0

    def read(self, n=None):
        return None

    def write(self, b):
        return len(b)


class I2C:
    def __init__(self, *a, **k):
        pass

    def readfrom_mem(self, addr, reg, n):
        return bytes(n)

    def writeto_mem(self, addr, reg, buf):
        pass


class WDT:
    def __init__(self, *a, **k):
        pass

    def feed(self):
        pass


class RTC:
    def datetime(self, t=None):
        return (2026, 11, 14, 5, 12, 0, 0, 0)


class ADC:
    def __init__(self, n):
        self.n = n

    def read_u16(self):
        return 0
'''

FAKE_BLUETOOTH = '''
FLAG_READ = 2
FLAG_WRITE = 8
FLAG_NOTIFY = 16
FLAG_WRITE_NO_RESPONSE = 4


class UUID:
    def __init__(self, v):
        self.v = v


class BLE:
    def __init__(self):
        pass

    def active(self, *a):
        return True

    def config(self, *a, **k):
        return None

    def irq(self, f):
        pass

    def gatts_register_services(self, s):
        return ((1, 2),)

    def gap_advertise(self, *a, **k):
        pass
'''

FAKE_SECRETS = '''
HUB = "check.azure-devices.net"
DEVICE_ID = "check"
SAS_TOKEN = "none"
'''


def write(name, text):
    with open(STUB + "/" + name, "w") as f:
        f.write(text)


def norm(x):
    """JSON shape: tuples -> lists (the vectors come from JSON)."""
    return json.loads(json.dumps(x))


def same(a, b):
    if isinstance(a, float) or isinstance(b, float):
        try:
            return abs(a - b) <= 1e-9 * max(1.0, abs(a), abs(b))
        except TypeError:
            return False
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(same(x, y) for x, y in zip(a, b))
    if isinstance(a, dict) and isinstance(b, dict):
        return sorted(a) == sorted(b) and all(same(a[k], b[k]) for k in a)
    return a == b


def mem_free():
    try:
        return gc.mem_free()
    except AttributeError:               # CPython (a dry run of this script)
        return 0


def cpython_time():
    """A dry run under CPython: the ticks_* of MicroPython (no wrap below
    2^29 ms, like the vectors)."""
    import time
    if not hasattr(time, "ticks_add"):
        time.ticks_ms = lambda: int(time.time() * 1000)
        time.ticks_us = lambda: int(time.time() * 1000000)
        time.ticks_add = lambda a, b: a + b
        time.ticks_diff = lambda a, b: a - b
        time.sleep_ms = lambda ms: None


RING_LINES = 40                  # distinct lines, built before the lock


def ring_check(bad):
    """12.1 D4: LogRingStatic.add() allocates nothing once the ring exists
    -- micropython.heap_lock() around the calls (any allocation raises
    MemoryError). Lines like real log lines, one of maxlen - 1 and one
    longer than maxlen (cut). While-loops: no iterator object."""
    try:
        import micropython
    except ImportError:                  # CPython dry run
        print("ring: no micropython module -- heap_lock check skipped")
        return
    try:
        from ble_log import LogRingStatic
    except Exception as e:
        bad.append("ring: import %s %s" % (type(e).__name__, e))
        return
    r = LogRingStatic(120, 140)
    lines = ["[%d] A: seq=%d 23003/nbiot lat=812ms tls=1.2s tx=%d mJ"
             % (1000 + i, 10000 + i, 300 + i) for i in range(RING_LINES - 2)]
    lines.append("x" * 139)
    lines.append("y" * 300)
    gc.collect()
    n = 0
    ok = True
    micropython.heap_lock()
    try:
        while n < 400:
            r.add(lines[n % RING_LINES])
            n += 1
    except MemoryError:
        ok = False
    micropython.heap_unlock()
    if not ok:
        bad.append("ring: LogRingStatic.add() allocated (MemoryError under "
                   "heap_lock after %d lines)" % n)
        return
    got, tot = r.since(0)
    want = [lines[i % RING_LINES][:140] for i in range(400 - 120, 400)]
    if tot != 400 or got != want:
        bad.append("ring: since(0) after 400 lines differs (total %d)" % tot)
        return
    print("ring: 400 x LogRingStatic.add() under heap_lock, no allocation")


def main():
    cpython_time()
    try:
        os.mkdir(STUB)
    except OSError:
        pass
    write("_fk_machine.py", FAKE_MACHINE)
    write("_fk_bluetooth.py", FAKE_BLUETOOTH)
    write("secrets.py", FAKE_SECRETS)
    sys.path.insert(0, SRC)
    sys.path.insert(0, STUB)
    import _fk_machine
    import _fk_bluetooth
    sys.modules["machine"] = _fk_machine
    sys.modules["bluetooth"] = _fk_bluetooth
    bad = []
    mods = sorted(f[:-3] for f in os.listdir(SRC) if f.endswith(".py"))
    n_ok = import_all(mods, bad, "")
    n_m = chain_check(bad, "")
    # the board 2A profile: the same modules again, config.BOARD = "2A"
    for m in mods:
        if m != "config" and m in sys.modules:
            del sys.modules[m]
    import config
    config.BOARD = "2A"
    config.SENSOR_ID = "ina228_3v3"
    config.PWRKEY_PIN = None
    import_all(mods, bad, "2A: ")
    chain_check(bad, "2A: ")
    try:
        import board
        import mdm_pwr2a
        if board.MODEM_POWER != "switch" or \
                mdm_pwr2a.Power is not mdm_pwr2a.Power2A:
            bad.append("2A: board %s / Power %s" % (
                board.MODEM_POWER, mdm_pwr2a.Power.__name__))
    except Exception as e:
        bad.append("2A: %s %s" % (type(e).__name__, e))
    ring_check(bad)
    n_v = vectors(bad)
    for b in bad[:40]:
        print("  " + b)
    if bad:
        print("mp_check FAILED: %d problem(s)" % len(bad))
        sys.exit(1)
    print("mp_check OK: %d modules imported (dev kit + 2A), BG95 chain ok "
          "(%d methods), %d vectors same as CPython" % (n_ok, n_m, n_v))


def import_all(mods, bad, tag):
    """Import every module (app without its run()). -> modules imported."""
    gc.collect()
    m0 = mem_free()
    n_ok = 0
    for m in mods:
        if m in SKIP or m == "app":
            continue
        try:
            __import__(m)
            n_ok += 1
        except Exception as e:
            bad.append("import %s: %s %s" % (m, type(e).__name__, e))
    # app without its last line (run() would start the node)
    try:
        with open(SRC + "/app.py") as f:
            src = f.read()
        tail = "\nrun()\n"
        if not src.endswith(tail):
            bad.append("app.py does not end with run()")
        else:
            ns = {"__name__": "app"}
            exec(src[:-len(tail) + 1], ns)
            if "run" not in ns:
                bad.append("app: no run()")
            n_ok += 1
    except Exception as e:
        bad.append("app: %s %s" % (type(e).__name__, e))
    gc.collect()
    print("%simported %d modules, heap used by the imports %d B"
          % (tag, n_ok, m0 - mem_free()))
    return n_ok


def _own(cls):
    try:
        return list(cls.__dict__)
    except AttributeError:              # a port without class __dict__
        return dir(cls)


def chain_check(bad, tag):
    """Every method of the chain is reachable from BG95 and is the one of
    the LATEST class of the chain defining it (Power2A overrides Power on
    board 2A; on the dev kit mdm_pwr2a.Power IS mdm_power.Power)."""
    n_m = 0
    try:
        import bg95
        import at, mdm_power, mdm_pwr2a, mdm_reg, mdm_sel, mdm_data
        import mdm_psm, mdm_probe, mdm_gnss
        chain = []
        for c in (at.At, mdm_power.Power, mdm_pwr2a.Power, mdm_reg.Reg,
                  mdm_sel.Sel, mdm_data.Data, mdm_psm.Psm, mdm_probe.Probe,
                  mdm_gnss.Gnss):
            if c not in chain:
                chain.append(c)
        for i, cls in enumerate(chain):
            for k in _own(cls):
                if k.startswith("__") and k != "__init__":
                    continue
                if not callable(getattr(cls, k)):
                    continue
                owner = cls
                for later in chain[i + 1:]:
                    if k in _own(later):
                        owner = later
                got = getattr(bg95.BG95, k, None)
                if got is None:
                    bad.append("%sBG95.%s missing (from %s)"
                               % (tag, k, cls.__name__))
                elif got is not getattr(owner, k):
                    bad.append("%sBG95.%s is not %s.%s"
                               % (tag, k, owner.__name__, k))
                n_m += 1
        print("%smodem chain: %d methods reachable from BG95 (%s)"
              % (tag, n_m, mdm_pwr2a.Power.__name__))
    except Exception as e:
        bad.append("%smodem chain: %s %s" % (tag, type(e).__name__, e))
    return n_m


def vectors(bad):
    """The pure modules: the calls recorded under CPython."""
    with open(VEC) as f:
        vec = json.load(f)
    n_v = 0
    for mod, fn, args, want, want_args in vec["calls"]:
        try:
            m = __import__(mod)
            got = norm(getattr(m, fn)(*args))
            got_args = norm(args)          # what the call did to them
        except Exception as e:
            got = "EXC %s %s" % (type(e).__name__, e)
            got_args = None
        n_v += 1
        if not same(got, want) or not same(got_args, want_args):
            bad.append("%s.%s%s -> %s, CPython %s" % (
                mod, fn, tuple(args), str(got)[:80], str(want)[:80]))
    print("vectors: %d calls of %s" % (n_v, ", ".join(vec["modules"])))
    return n_v


main()
