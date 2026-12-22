# store.py -- all state that must survive a restart (the flash).
# Role: the ONE owner of the state files and their formats: seq, the boot
#   counters and health.json (silence, rescue stage, pulses, proofs),
#   the pending queue, the profile cache, the black box and arm.txt,
#   calib.json, the site label, per-combo marks (rat_absent, act_low_skip,
#   c_redo, edrx sleep, last B), plmn_good.
# Rule: a state that lasts hours lives HERE, one valid until the end of a
#   slot may live in RAM. Every write goes through write_atomic(); a failed
#   write never stops measuring.
# Does not: talk to the modem or decide anything.
# Public: see the functions (pending_*, probed_*, health_*, arm/disarm,
#   bb_*, calib_*, silent_*, ...).
# Called by: app and every mode / service module.
import json
import os

import config as cfg
import util
from util import log, now_epoch, age_s, write_atomic, read_file, replace_file
from util import exists, remove

# ---------------- file names ----------------
BOOT_FILE = "boot.txt"
SEQ_FILE = "seq.txt"
PENDING_FILE = "pending.jsonl"
PROBED_FILE = "probed.json"          # when each combo was profiled
HEALTH_FILE = "health.json"          # rescue: silence, boot count, stage
PLMN_GOOD_FILE = "plmn_good.txt"     # last network where DATA went through
RAT_FILE = "rat_state.json"          # rat_absent / rejected per combo
ARM_FILE = "arm.txt"                 # "a dangerous operation is running"
SILENT_FILE = "silent.json"          # silent modem: backoff + silence guess
BB_FILE = "bb.txt"                   # black box (log lines while armed)
BB_OLD_FILE = "bb_old.txt"           # previous black box (rotation)
RESET_WHY_FILE = "reset_why.txt"     # why the firmware itself restarted
CALIB_FILE = "calib.json"            # the board's hardware floor

# 200 lines (~100 kB) cover ~33 h of outage; overflow is reported.
PENDING_MAX = 200
PENDING_MAX_BYTES = 120000
PROBED_MAX = 40

DROPPED = [0]                        # messages dropped for a full queue


# ---------------- boot and seq ----------------
def boot_count():
    """Boot number. Grows even when nothing else works -- the only way to
    see a restart loop in the data."""
    n = 0
    try:
        n = int(read_file(BOOT_FILE, "0") or 0)
    except Exception:
        n = 0
    n += 1
    try:
        write_atomic(BOOT_FILE, str(n))
    except Exception as e:
        log("boot_count: write failed:", e)
    return n


def seq_load():
    try:
        return int(read_file(SEQ_FILE, "0") or 0)
    except Exception:
        return 0


def seq_save(n):
    try:
        write_atomic(SEQ_FILE, str(n))
    except Exception as e:
        log("seq_save failed:", e)


# ---------------- health.json: rescue across restarts ----------------
#   last_ok_publish  epoch of the last SUCCESSFUL publish
#   boots_since_ok   boots since then
#   stage            last rescue stage (data only)
#   pwrkey_wake      a PWRKEY pulse has provably woken the module
#   revives          lifetime count of revives with level != 0
#   last_b           {"plmn/rat": epoch} of the last successful mode B
#   gnss             {"try_t", "t", "fix", "geo"} of the last mode G
#                    (geo = the cell of the fix, TAC per combo, a move)
#   site             the place label (BLE "site <name>")
_HEALTH = [None]
# this start follows a REPL stop -- the silence counts from the start
REPL_BOOT = [False]


def health():
    """Rescue state. From flash once, then from RAM."""
    if _HEALTH[0] is None:
        h = {}
        try:
            v = json.loads(read_file(HEALTH_FILE, "{}") or "{}")
            if isinstance(v, dict):
                h = v
        except Exception:
            h = {}
        h.setdefault("last_ok_publish", 0)
        h.setdefault("boots_since_ok", 0)
        h.setdefault("stage", 0)
        h.setdefault("pwrkey_wake", False)
        _HEALTH[0] = h
    return _HEALTH[0]


def health_save():
    try:
        write_atomic(HEALTH_FILE, json.dumps(health()))
    except Exception as e:
        log("health_save failed:", e)


def health_boot():
    """Call at start, BEFORE any measuring. Returns the state after +1.
    a start after a REPL stop (Ctrl+C = a human at the node,
    repl_stop_mark) is not a failed boot -- three of them after the
    benches once started rescue stage 1 for nothing."""
    h = health()
    if h.pop("repl_stop", None):
        REPL_BOOT[0] = True
        log("start after a REPL stop -- boots_since_ok not counted, the "
            "silence counts from now")
    else:
        h["boots_since_ok"] = int(h.get("boots_since_ok", 0)) + 1
    health_save()
    return h


def repl_stop_mark():
    """app.run() ended by Ctrl+C (KeyboardInterrupt, not a reset)."""
    health()["repl_stop"] = True
    health_save()


_OK_UNSTAMPED = [False]
_OK_TICKS = [None]


def ok_ticks():
    """ticks_ms of the last good publish of THIS run (None = none yet) --
    the silence when the RTC never synced."""
    return _OK_TICKS[0]


def health_ok_publish():
    """Data went through -- the only moment the node counts as healthy.
    the STAMP only with a synced RTC. Before sync_rtc() the
    counters are cleared and the stamp waits for health_rtc_synced() (a
    2021 stamp once gave silence 181 245 357 s after the sync)."""
    h = health()
    # a state change is written immediately, otherwise once per hour
    changed = bool(h.get("boots_since_ok")) or bool(h.get("stage")) \
        or not h.get("last_ok_publish")
    _OK_TICKS[0] = util.time.ticks_ms()
    if util.epoch_valid():
        h["last_ok_publish"] = now_epoch()
        _OK_UNSTAMPED[0] = False
    else:
        _OK_UNSTAMPED[0] = True
    h["boots_since_ok"] = 0
    h["stage"] = 0
    _DEAF[0] = False                   # data passes: the series is over
    if changed or (now_epoch() - int(h.get("_written", 0) or 0)) >= 3600:
        h["_written"] = now_epoch()
        health_save()


def health_rtc_synced():
    """Call after a successful sync_rtc(): a publish that went through
    before the sync gets its stamp now."""
    if _OK_UNSTAMPED[0] and util.epoch_valid():
        _OK_UNSTAMPED[0] = False
        health()["last_ok_publish"] = now_epoch()
        health_save()


# ---------------- silent modem: backoff across restarts ----------------
_SILENT = [None]
_SILENT_EST = [False]


def silent_state():
    """{"n": silent boots, "i": backoff index, "waited_s": sum,
    "reported": message sent}. From flash once, then from RAM."""
    if _SILENT[0] is None:
        v = {}
        try:
            x = json.loads(read_file(SILENT_FILE, "{}") or "{}")
            if isinstance(x, dict):
                v = x
        except Exception:
            v = {}
        # an older firmware used Czech keys; keep reading them
        if "waited_s" not in v and "cekano_s" in v:
            v["waited_s"] = v.pop("cekano_s")
        if "reported" not in v and "hlaseno" in v:
            v["reported"] = v.pop("hlaseno")
        v.setdefault("n", 0)
        v.setdefault("i", 0)
        v.setdefault("waited_s", 0)
        v.setdefault("reported", False)
        _SILENT[0] = v
    return _SILENT[0]


def silent_mark(backoff_s):
    """The module was silent again; returns the state after the write."""
    v = silent_state()
    v["n"] = int(v.get("n", 0)) + 1
    v["waited_s"] = int(v.get("waited_s", 0)) + int(backoff_s)
    v["i"] = int(v.get("i", 0)) + 1
    try:
        write_atomic(SILENT_FILE, json.dumps(v))
    except Exception as e:
        log("silent_mark failed:", e)
    return v


def silent_reported():
    """modem_silent is sent ONCE, not at every boot."""
    v = silent_state()
    v["reported"] = True
    try:
        write_atomic(SILENT_FILE, json.dumps(v))
    except Exception as e:
        log("silent_reported failed:", e)


def silent_clear():
    """The module answered -> backoff from the start."""
    if not silent_state().get("n") and not exists(SILENT_FILE):
        return
    _SILENT[0] = {"n": 0, "i": 0, "waited_s": 0, "reported": False}
    remove(SILENT_FILE)


def silent_backoff_s(table):
    """How long to wait before the next start; the last value repeats."""
    if not table:
        return 60
    return table[min(int(silent_state().get("i", 0)), len(table) - 1)]


def silent_s():
    """How long nothing went out, in s; None = unknown.

    From the epoch normally. After a restart the RTC is unsynced and the
    difference is negative -- then an ESTIMATE from the backoffs actually
    waited is returned (silent_est() says so)."""
    _SILENT_EST[0] = False
    h = health()
    last = h.get("last_ok_publish") or 0
    # a stamp or a clock of an unsynced RTC is no silence at all
    a = age_s(last)
    if a is not None:
        return a
    guess = int(silent_state().get("waited_s", 0))
    if guess > 0:
        _SILENT_EST[0] = True
        return guess
    return None


def silent_est():
    """Was the last silent_s() an estimate? Goes to data as silent_est."""
    return bool(_SILENT_EST[0])


def boots_since_ok():
    return int(health().get("boots_since_ok", 0))


def pwrkey_wake_ok():
    """Has a PWRKEY pulse provably woken the module (it answered AT)?"""
    return bool(health().get("pwrkey_wake"))


def pwrkey_wake_mark():
    """Record a successful wake by pulse. Call only after an AT answer."""
    h = health()
    if h.get("pwrkey_wake"):
        return
    h["pwrkey_wake"] = True
    health_save()
    log("PWRKEY: first proven wake-up written to health.json")


def revive_mark(level):
    """A revive with level != 0 happened. health.json: revives (+1, reset
    by nothing -- a lifetime counter), last_revive_level."""
    h = health()
    h["revives"] = int(h.get("revives", 0)) + 1
    h["last_revive_level"] = level
    health_save()


def health_stage_set(stage):
    h = health()
    if h.get("stage") != stage:
        h["stage"] = stage
        health_save()


# Epochs below this are an unsynced RTC (2025-01-01): "unknown", never age.
EPOCH_MIN = util.EPOCH_VALID


def last_b(key):
    """Epoch of the last successful mode B on "plmn/rat", or None.
    Survives a restart; an epoch from an unsynced RTC reads as None."""
    v = (health().get("last_b") or {}).get(key)
    try:
        v = int(v)
    except (TypeError, ValueError):
        return None
    return v if v >= EPOCH_MIN else None


def last_b_set(key, epoch):
    """Written after a successful B only; ignored with an unsynced RTC."""
    if not epoch or epoch < EPOCH_MIN:
        return
    h = health()
    lb = h.get("last_b")
    if not isinstance(lb, dict):
        lb = {}
    lb[key] = int(epoch)
    h["last_b"] = lb
    health_save()


def gnss_load():
    """Last GNSS try and fix from flash: {"try_t", "t", "fix"}; missing
    keys = never. Mode G stays once a day across restarts."""
    g = health().get("gnss")
    return g if isinstance(g, dict) else {}


def gnss_save(try_t, t, fix, geo=None):
    """After every mode G (and a change of the cell state). fix is
    reduced to what telemetry carries; geo = the cell of the fix."""
    if not try_t or try_t < EPOCH_MIN:
        return
    h = health()
    g = {"try_t": int(try_t)}
    if fix and t and t >= EPOCH_MIN:
        g["t"] = int(t)
        g["fix"] = dict([(k, fix[k]) for k in ("lat", "lon", "hdop", "src")
                         if fix.get(k) is not None])
        if geo:
            g["geo"] = geo
    h["gnss"] = g
    health_save()


SITE_CHARS = "abcdefghijklmnopqrstuvwxyz0123456789-"
SITE_MAX = 24


def site_ok(name):
    """a-z, 0-9, '-', 1..24 characters (it becomes a tag in the cloud:
    nothing personal, no spaces)."""
    if not name or len(name) > SITE_MAX:
        return False
    for ch in name:
        if ch not in SITE_CHARS:
            return False
    return True


def site():
    """The place label of every message (ops.site)."""
    s = health().get("site")
    if s:
        return s
    import config as cfg
    return getattr(cfg, "SITE_DEFAULT", "domov")


def site_set(name):
    """Store a valid label; returns the old one, or None when refused."""
    if not site_ok(name):
        return None
    old = site()
    health()["site"] = name
    health_save()
    return old


# ---------------- last working network ----------------
_PLMN_GOOD = [None]


def plmn_good():
    """Last network where DATA went through. Survives a restart."""
    if _PLMN_GOOD[0] is None:
        _PLMN_GOOD[0] = read_file(PLMN_GOOD_FILE, "") or ""
    return _PLMN_GOOD[0] or None


def plmn_good_save(plmn):
    if not plmn or plmn == "unknown" or _PLMN_GOOD[0] == plmn:
        return                             # unchanged, spare the flash
    _PLMN_GOOD[0] = plmn
    try:
        write_atomic(PLMN_GOOD_FILE, plmn)
        log("Last working network: %s" % plmn)
    except Exception as e:
        log("plmn_good_save failed:", e)


def plmn_good_forget():
    """Rescue stage 4: even the last known network may be gone (abroad)."""
    _PLMN_GOOD[0] = ""
    remove(PLMN_GOOD_FILE)


# ---------------- dangerous-operation flag ----------------
_ARMED = [None]                      # RAM mirror of arm.txt (no flash reads)


def arm(what):
    """Flash flag: an operation runs after which a crash would leave the
    module in a dangerous state (armed PSM, manual operator selection).
    Both are persistent in the module."""
    _ARMED[0] = what
    try:
        write_atomic(ARM_FILE, what)
    except Exception as e:
        log("arm failed:", e)


def disarm():
    _ARMED[0] = None
    remove(ARM_FILE)


# ---------------- black box ----------------
# The RAM log ring does not survive a restart and nobody is at the node.
# Lines are appended while armed, inside revive() and during a whole mode
# (util.BB_MODE); two files of BB_MAX_B each (~8 kB). Each line starts
# with ticks_ms // 1000 (the RTC is not valid after a restart).
def bb_write(line):
    """Hook for util.log(): append the line when armed, forced or inside
    a mode."""
    if not (_ARMED[0] or util.BB_FORCE[0] or util.BB_MODE[0]):
        return
    try:
        with open(BB_FILE, "a") as f:
            f.write(line[:160] + "\n")
        if os.stat(BB_FILE)[6] > cfg.BB_MAX_B:
            replace_file(BB_FILE, BB_OLD_FILE)
    except Exception:
        pass                             # the black box must never break


def bb_tail(n=700):
    """The last n characters over both black-box files."""
    out = ""
    for p in (BB_OLD_FILE, BB_FILE):
        try:
            with open(p) as f:
                out += f.read()
        except Exception:
            pass
    return out[-n:] if n else out


# ---------------- reset_why ----------------
# On RP2350 machine.reset() and the watchdog give the same reset_cause 3,
# so whoever restarts on purpose writes the reason first.
def reset_why_set(why):
    try:
        write_atomic(RESET_WHY_FILE, str(why))
    except Exception as e:
        log("reset_why_set failed:", e)


def reset_why_pop():
    """Read and delete the reason (None = no deliberate restart)."""
    v = read_file(RESET_WHY_FILE, None)
    remove(RESET_WHY_FILE)
    return v or None


# ---------------- deaf module in the current rescue series ----------
_DEAF = [False]


def deaf_mark():
    _DEAF[0] = True


def deaf():
    """A revive with level != 0 happened since the last good publish."""
    return bool(_DEAF[0])


def was_armed():
    """Flag text (truthy string) or None."""
    if not exists(ARM_FILE):
        return None
    return read_file(ARM_FILE, "?") or "?"


# ---------------- profile cache ----------------
_PROBED = [None]


def _key(plmn, rat):
    return "%s/%s" % (plmn or "unknown", rat)


def probed():
    """Profiled combos: key -> {"t","ok"}. From flash once, then RAM
    (profile_due() runs ten times a second)."""
    if _PROBED[0] is None:
        try:
            v = json.loads(read_file(PROBED_FILE, "{}") or "{}")
            _PROBED[0] = v if isinstance(v, dict) else {}
        except Exception:
            _PROBED[0] = {}
    return _PROBED[0]


def probed_add(plmn, rat, ok=True, **extra):
    """Store a profile result. Also on FAILURE: the cache means "tried
    here", not "succeeded" -- otherwise a failing network loops forever."""
    v = probed()
    e = {"t": now_epoch(), "ok": bool(ok)}
    old = v.get(_key(plmn, rat)) or {}
    # sticky flags survive a rewrite (the kind of the last
    # complete profile -- read by the next P after its "started" write)
    for k in ("variable", "kind", "rai_t", "psm_cycle_t", "tau_min_s",
              "psm_ng"):
        if old.get(k) and k not in extra:
            e[k] = old[k]
    e.update(extra)
    v[_key(plmn, rat)] = e
    if len(v) > PROBED_MAX:
        for o in sorted(v, key=lambda x: v[x].get("t", 0))[:len(v) - PROBED_MAX]:
            del v[o]
    try:
        write_atomic(PROBED_FILE, json.dumps(v))
    except Exception as err:
        log("probed_add failed:", err)


def probed_age_s(plmn, rat):
    e = probed().get(_key(plmn, rat))
    return age_s(e.get("t")) if e else None


def probed_ok(plmn, rat):
    e = probed().get(_key(plmn, rat))
    return bool(e and e.get("ok"))


def probed_forget(plmn=None, rat=None):
    """Force a new profile (BLE "f"). No argument = forget all."""
    v = probed()
    if plmn is None:
        v.clear()
    else:
        v.pop(_key(plmn, rat), None)
    try:
        write_atomic(PROBED_FILE, json.dumps(v))
    except Exception as e:
        log("probed_forget failed:", e)


# ---------------- RAT availability per combo ----------------
# {"plmn/rat": {"fails": n in a row, "t": epoch marked, "why", "cause"}}
_RAT = [None]


def rat_state():
    if _RAT[0] is None:
        try:
            v = json.loads(read_file(RAT_FILE, "{}") or "{}")
            _RAT[0] = v if isinstance(v, dict) else {}
        except Exception:
            _RAT[0] = {}
    return _RAT[0]


def _rat_save():
    try:
        write_atomic(RAT_FILE, json.dumps(rat_state()))
    except Exception as e:
        log("rat state not saved:", e)


def rat_fail(plmn, rat, why="rat_absent", cause=None):
    """One failed registration on (plmn, rat). From RAT_ABSENT_FAILS in a
    row on the combo is marked (why rat_absent or rejected) and skipped
    for RAT_ABSENT_RECHECK_S. Returns (fails in a row, marked now)."""
    st = rat_state()
    e = st.get(_key(plmn, rat)) or {}
    e["fails"] = e.get("fails", 0) + 1
    marked = e["fails"] >= cfg.RAT_ABSENT_FAILS
    if marked:
        e["t"], e["why"] = now_epoch(), why
    if cause is not None:
        e["cause"] = cause
    st[_key(plmn, rat)] = e
    _rat_save()
    return e["fails"], marked


def rat_ok(plmn, rat):
    """A registration on (plmn, rat) worked: forget failures and marks."""
    if rat_state().pop(_key(plmn, rat), None) is not None:
        _rat_save()


def rat_absent(plmn, rat):
    """Marked within RAT_ABSENT_RECHECK_S? An unknown epoch (RTC not set
    after a restart) = not absent: trying costs one registration."""
    e = rat_state().get(_key(plmn, rat))
    if not e or not e.get("t"):
        return False
    a = age_s(e["t"])
    return a is not None and a < cfg.RAT_ABSENT_RECHECK_S


# ---------------- store & forward ----------------
def pending_recover():
    """Finish a rename interrupted mid-flush (.tmp exists, original not)."""
    tmp = PENDING_FILE + ".tmp"
    if exists(tmp) and not exists(PENDING_FILE):
        try:
            replace_file(tmp, PENDING_FILE)
            log("pending: interrupted flush recovered")
        except Exception as e:
            log("pending_recover failed:", e)
    elif exists(tmp):
        remove(tmp)


def pending_count():
    n = 0
    try:
        with open(PENDING_FILE) as f:
            for _ in f:
                n += 1
    except Exception:
        return 0
    return n


def pending_bytes():
    try:
        import os
        return os.stat(PENDING_FILE)[6]
    except Exception:
        return 0


def pending_trim():
    """Drop the OLDEST messages to fit the cap; the count goes to data
    (ops.dropped) -- silent drops would leave unexplained seq gaps."""
    n = pending_count()
    b = pending_bytes()
    if n <= PENDING_MAX and b <= PENDING_MAX_BYTES:
        return 0
    keep = []
    try:
        with open(PENDING_FILE) as f:
            for ln in f:
                ln = ln.strip()
                if ln:
                    keep.append(ln)
    except Exception:
        return 0
    drop = 0
    while len(keep) > PENDING_MAX or sum([len(x) + 1 for x in keep]) > PENDING_MAX_BYTES:
        if not keep:
            break
        keep.pop(0)
        drop += 1
    try:
        write_atomic(PENDING_FILE, "\n".join(keep) + ("\n" if keep else ""))
    except Exception as e:
        log("pending_trim failed:", e)
        return 0
    DROPPED[0] += drop
    if drop:
        log("pending: dropped %d oldest messages (total %d)"
            % (drop, DROPPED[0]))
    return drop


def pending_append(payload_str):
    try:
        with open(PENDING_FILE, "a") as f:
            f.write(payload_str + "\n")
    except Exception as e:
        log("pending_append failed:", e)
        return False
    pending_trim()
    return True


def pending_add_batch(payloads):
    """A whole batch into the queue in ONE write (littlefs commits a
    file on close: all lines or none), BEFORE the batch is sent -- a crash
    anywhere in the send delays the results, it does not lose them."""
    try:
        with open(PENDING_FILE, "a") as f:
            f.write("".join([p + "\n" for p in payloads]))
    except Exception as e:
        log("pending_add_batch failed:", e)
        return False
    pending_trim()
    return True


def pending_remove(lines):
    """Drop the lines that WERE sent (exact match; every batch line is
    unique by bid/bi), in one rewrite at the end of the batch. Streams
    line by line like flush() (200 messages would exhaust the heap).
    Returns the number removed."""
    drop = set(lines)
    if not drop:
        return 0
    tmp = PENDING_FILE + ".tmp"
    n = kept = 0
    try:
        with open(PENDING_FILE) as src, open(tmp, "w") as dst:
            for ln in src:
                s = ln.strip()
                if not s:
                    continue
                if s in drop:
                    n += 1
                    continue
                dst.write(s + "\n")
                kept += 1
    except Exception as e:
        log("pending_remove failed:", e)
        remove(tmp)
        return 0
    if kept:
        replace_file(tmp, PENDING_FILE)
    else:
        remove(tmp)
        remove(PENDING_FILE)
    return n


# ---------------- pulse times across restarts ----------------
def pulses_load():
    """{"pwrkey": [epoch], "reset": [epoch]} of the last hour (health)."""
    v = health().get("pulses")
    return v if isinstance(v, dict) else {}


def pulses_save(epochs):
    """After every pulse (rare: a few per hour at most)."""
    h = health()
    h["pulses"] = epochs
    health_save()


# ---------------- the board's hardware floor (calib.json) ----------------
# One file per piece of hardware: {"board", "sensor", "hw_floor_ma",
# "sigma_ma", "method" (qpowd / psm_plateau), "t", "fw"[, "pending"]}.
# The board id is a fixed string from config (never IMSI/ICCID/IMEI).
_CALIB = [None]


def calib_load():
    if _CALIB[0] is None:
        try:
            v = json.loads(read_file(CALIB_FILE, "{}") or "{}")
            _CALIB[0] = v if isinstance(v, dict) else {}
        except Exception:
            _CALIB[0] = {}
    return _CALIB[0]


def calib_save(c):
    _CALIB[0] = c
    try:
        write_atomic(CALIB_FILE, json.dumps(c))
    except Exception as e:
        log("calib_save failed:", e)


def calib_get(board, sensor):
    """The stored floor of THIS board and sensor, or {}."""
    c = calib_load()
    if c.get("board") == board and c.get("sensor") == sensor \
            and c.get("hw_floor_ma") is not None:
        return c
    return {}


def calib_due(board, sensor, period_s):
    """Calibrate now? No floor, a drift waiting for its second
    measurement, or older than period_s (an unknown age = due)."""
    c = calib_get(board, sensor)
    if not c or c.get("pending") is not None:
        return True
    a = age_s(c.get("t"))
    return a is None or a >= period_s


def calib_update(board, sensor, val, sigma, method, fw, drift_ma,
                 repeat_ma):
    """A new measurement. Within drift_ma of the stored value -> written;
    further -> calib_drift, NOT written until a second measurement agrees
    with the first one within repeat_ma. Returns {"drift",
    "prev_ma", "written"}."""
    c = calib_get(board, sensor)
    out = {"drift": False, "written": False}
    new = {"board": board, "sensor": sensor, "hw_floor_ma": val,
           "sigma_ma": sigma, "method": method, "fw": fw,
           "t": now_epoch() if util.epoch_valid() else 0}
    if c:
        out["prev_ma"] = c.get("hw_floor_ma")
        if abs(val - c["hw_floor_ma"]) > drift_ma:
            pend = c.get("pending")
            if pend is not None and abs(val - pend) <= repeat_ma:
                out["drift_confirmed"] = True
            else:
                c["pending"] = val
                calib_save(c)
                out["drift"] = True
                return out
    old = calib_load()
    if old.get("i0_ma") is not None and old.get("board") == board \
            and old.get("sensor") == sensor:
        new["i0_ma"] = old["i0_ma"]     # board 2A: kept with the floor
    calib_save(new)
    out["written"] = True
    return out


def calib_zero(board, sensor, i0_ma):
    """Board 2A: the current with the modem branch off (the offset of the
    INA228, B4 step 4) -> "i0_ma" of calib.json; another board / sensor
    starts a new file (calib_get then has no floor: calibration due)."""
    c = calib_load()
    if c.get("board") != board or c.get("sensor") != sensor:
        c = {"board": board, "sensor": sensor}
    elif c.get("i0_ma") is not None and abs(c["i0_ma"] - i0_ma) < 0.001:
        return                          # the same: no flash write
    else:
        c = dict(c)
    c["i0_ma"] = i0_ma
    calib_save(c)


# ---------------- an interrupted mode C, again -------------------------
# health.json "c_redo": {"plmn/rat": {"t", "why", "retry_t"}}. An interrupted
# C (plmn_drift, reg_timeout, restore_failed) runs again in the NEXT slot of
# the combo, a retry at most once per period (24 h).
def c_redo():
    v = health().get("c_redo")
    return v if isinstance(v, dict) else {}


def c_redo_mark(key, why, retry=False):
    d = c_redo()
    e = d.get(key) or {}
    e["t"] = now_epoch()
    e["why"] = why
    if retry:
        e["retry_t"] = now_epoch()
        e["retries"] = int(e.get("retries", 0)) + 1
    d[key] = e
    health()["c_redo"] = d
    health_save()


def c_redo_clear(key):
    d = c_redo()
    if d.pop(key, None) is not None:
        health()["c_redo"] = d
        health_save()


# ---------------- eDRX sleep test, once per 24 h per combo --------------
def edrx_sleep_age_s(key):
    v = (health().get("edrx_sleep") or {}).get(key)
    return age_s(v) if v else None


def edrx_sleep_mark(key):
    d = health().get("edrx_sleep")
    if not isinstance(d, dict):
        d = {}
    d[key] = now_epoch()
    health()["edrx_sleep"] = d
    health_save()


# ---------------- ACT_LOW: proven PSM wake, skip per combo ---------------
# health.json "psm_wake": {"board", "t"} -- written ONCE, after a mode B whose
# module slept, woke by PWRKEY and had CPSMS=0 verified by reading. Keyed by
# the board: board 2A starts closed.
def psm_wake_ok(board):
    v = health().get("psm_wake")
    return isinstance(v, dict) and v.get("board") == board


def psm_wake_mark(board):
    if psm_wake_ok(board):
        return
    health()["psm_wake"] = {"board": board, "t": now_epoch()}
    health_save()
    log("PSM wake by PWRKEY proven on %s (B) -- written to health.json"
        % board)


# health.json "act_low_skip": {"plmn/rat": {"t", "why"}}. A failed ACT_LOW
# (wake, CPSMS=0, revive) turns it off for the combo for period_s. A stamp
# written before the RTC was set restarts once it is (an unknown age
# never ends the skip early).
def act_low_skip(key, period_s):
    d = health().get("act_low_skip")
    e = d.get(key) if isinstance(d, dict) else None
    if not isinstance(e, dict) or not e.get("t"):
        return False
    a = age_s(e["t"])
    if a is None:
        if util.epoch_valid() and not util.epoch_valid(e["t"]):
            e["t"] = now_epoch()
            health_save()
        return True
    return a < period_s


def migrate_1105c():
    """Once: an ACT_LOW skip "revived_ok" written by FW 11.05b and older
    came from the blind CEREG (23003/catm: the attach not seen,
    the module slept, a revive woke it) -- removed, logged. Returns the
    combos removed."""
    h = health()
    if h.get("mig_1105c"):
        return []
    d = h.get("act_low_skip")
    gone = []
    if isinstance(d, dict):
        for k in [k for k, e in d.items()
                  if isinstance(e, dict) and e.get("why") == "revived_ok"]:
            del d[k]
            gone.append(k)
    h["mig_1105c"] = True
    health_save()
    for k in gone:
        log("ACT_LOW skip of %s (revived_ok, blind CEREG) removed by 11.05c"
            % k)
    return gone


def act_low_skip_mark(key, why):
    d = health().get("act_low_skip")
    if not isinstance(d, dict):
        d = {}
    d[key] = {"t": now_epoch(), "why": why}
    health()["act_low_skip"] = d
    health_save()
    log("ACT_LOW off for %s (%s)" % (key, why))
