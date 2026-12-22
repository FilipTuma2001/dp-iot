# b_watch.py -- the passive watch of a module that may sleep (mode B).
# Role: sample the current into 100 ms bins (sleepdet.Bins) and book the
#   URCs that time the sleep -- RRC release, +QPSMTIMER, PSM POWER DOWN --
#   with the UART READ-ONLY (pitfall 75); the URC timeline, the current
#   spikes after the expected entry and the AT answers of a module that did
#   not sleep (diagnostics of a "none" verdict).
# Does not: decide the verdict (sleepdet.analyze), wake the module or send
#   anything (mode_b).
# Public: _sleep_watch(ctx, plan), _spikes(b, feat, t3324), _diag_none(modem),
#   _diag2(modem) (used by mode_b only, hence the underscore).
# Called by: mode_b (psm_sleep_b, calib_floor, edrx_sleep_b).
import gc
import time

import config as cfg
import sleepdet
import util
from timers import psm_timer_of
from util import log, tick


# The RRC release must come within REL_WAIT_S of the registration (the
# inactivity timer: 4-21 s measured).
REL_WAIT_S = 90
# the diagnostics of a "none" verdict (a TMCZ NB case: the release,
# +QPSMTIMER 4200/120, no PSM POWER DOWN, 47.2 mA for 270 s)
URC_LOG_N = 16                # URCs of the watch with their times
URC_LOG_B = 300
SPIKES_N = 10                 # current spikes after the expected entry
DIAG_NONE_B = 260             # QPSMS? CPSMS? CEREG? QCSCON? QENG raw
DIAG_NONE_ONE_B = 80


def _sleep_watch(ctx, plan):
    """PASSIVE watch (UART read-only, pitfall 75): the current into 100 ms
    bins + the URCs that time the sleep -- RRC release (+QCSCON: 1,0),
    T3324 start (+QPSMTIMER, pitfall 104), PSM POWER DOWN. tick() after
    every bin (100 ms, at most 500 ms). The bins are allocated once for the
    whole cap (Bins.for_watch: > 400 s -> wider bins, the longest B watch
    930 s -> 300 ms). plan:
      {"t3324_s": granted Active}  until the entry + PSM_OBSERVE_S
      {"fixed_s": n}               exactly n s (floor, eDRX sleep)
    Returns {"bins", "t_rel_s", "e1_t_s", "timer", "why", "observe_s",
    "urc_log"}. The caller RELEASES the bins (the pool of sleepdet).
    A release / +QPSMTIMER / PSM POWER DOWN booked AFTER the point's CFUN=1
    (plan["t_on"]) but before the watch started is taken with a NEGATIVE
    time (VF Cat-M once: registration seen by CGATT at 13.2 s, the release
    at ~5 s -> the watch waited 90 s for another one, "no_release", while
    the module fell asleep at ~125 s). The first URC_LOG_N URCs with their
    times go to urc_log."""
    modem, meter = ctx["modem"], ctx["meter"]
    out = {"t_rel_s": None, "e1_t_s": None, "timer": None, "why": "ok"}
    fixed = plan.get("fixed_s")
    t3324 = plan.get("t3324_s") or 0
    tol = max(sleepdet.ENTRY_TOL_MIN_S, sleepdet.ENTRY_TOL_FRAC * t3324)
    cap = fixed if fixed else REL_WAIT_S + t3324 + tol + cfg.PSM_OBSERVE_S
    gc.collect()
    b = sleepdet.Bins.for_watch(cap)    # allocated once, at the cap
    if b.fallback:
        out["bins_fallback"] = True
    phase = 0
    t0 = time.ticks_ms()
    ulog = []
    if not fixed:
        _pre_watch(modem, plan.get("t_on"), t0, out, ulog)
    while True:
        el_ms = time.ticks_diff(time.ticks_ms(), t0)
        try:
            i = meter.sample() * 1000.0
        except Exception:
            i = 0.0
        if b.add(el_ms, i):
            tick()
            el = el_ms / 1000.0
            for ln in modem.urc_lines():
                s = ln.replace(" ", "")
                _urc_note(ulog, el, s)
                if s.startswith("+QCSCON:") and s.endswith("1,0"):
                    out["t_rel_s"] = el            # T3324 restarts here
                elif s.startswith("+QPSMTIMER:"):
                    out["timer"] = psm_timer_of(ln)
                    if out["t_rel_s"] is None:
                        out["t_rel_s"] = el
                elif "PSMPOWERDOWN" in s and out["e1_t_s"] is None:
                    out["e1_t_s"] = el
            ph = 5 if fixed else 3 if out["e1_t_s"] is not None else \
                2 if out["t_rel_s"] is not None else 1
            if ph != phase:
                phase = ph
                util.crumb("calib" if fixed else "b_sleep", ph)
            if fixed:
                end = fixed
            elif out["e1_t_s"] is not None:
                end = out["e1_t_s"] + cfg.PSM_OBSERVE_S
            elif out["t_rel_s"] is not None:
                end = out["t_rel_s"] + t3324 + tol + cfg.PSM_OBSERVE_S
            elif el >= REL_WAIT_S:
                out["why"] = "no_release"
                break
            else:
                end = None
            if end is not None and el >= min(end, cap):
                break
            if el >= cap:
                out["why"] = "cap"
                break
        time.sleep_ms(1)
    b.close()
    out["bins"] = b
    out["observe_s"] = round(b.t(len(b)), 1)
    if ulog:
        out["urc_log"] = "|".join(ulog)[:URC_LOG_B]
    return out


def _pre_watch(modem, t_on, t0, out, ulog):
    """What the reads booked between the point's CFUN=1 (t_on) and the
    start of the watch (t0) -- times from t0, negative."""
    if t_on is None:
        return

    def before(t):
        if t is None or time.ticks_diff(t, t_on) < 0 \
                or time.ticks_diff(t0, t) < 0:
            return None
        return -round(time.ticks_diff(t0, t) / 1000.0, 1)
    rel = before(modem.rrc_rel_at)
    pt = modem.last_psm_timer
    tpt = before(pt[2]) if pt else None
    if tpt is not None:
        out["timer"] = (pt[0], pt[1])
        ulog.append("%s:PSMT%d/%d" % (tpt, pt[0], pt[1]))
    if rel is None:
        rel = tpt                        # +QPSMTIMER comes AT the release
    else:
        ulog.insert(0, "%s:CSCON0" % rel)
    if rel is not None:
        out["t_rel_s"] = rel
        out["rel_before_watch"] = True
        log("B: the RRC release came %.1f s BEFORE the watch (registration "
            "seen late) -- timed from it (D15)" % -rel)
    e1 = before(modem.psm_down_at)
    if e1 is not None:
        out["e1_t_s"] = e1
        ulog.append("%s:PSMDOWN" % e1)


def _urc_note(ulog, el, s):
    """One URC of the watch into the timeline (spaces removed)."""
    if len(ulog) >= URC_LOG_N:
        return
    t = "%.1f" % el
    if s.startswith("+QCSCON:"):
        ulog.append(t + ":CSCON" + s[-1:])
    elif s.startswith("+QPSMTIMER:"):
        ulog.append(t + ":PSMT" + s[11:].replace(",", "/")[:14])
    elif "PSMPOWERDOWN" in s:
        ulog.append(t + ":PSMDOWN")
    elif s.startswith("+CEREG:"):
        ulog.append(t + ":CEREG" + s[7:8])
    elif s in ("RDY", "APPRDY"):
        ulog.append(t + ":" + s)
    elif s.startswith("+QIURC:"):
        ulog.append(t + ":QIURC")


def _spikes(b, feat, t3324):
    """Start times of the first SPIKES_N current spikes after the expected
    PSM entry (t_rel + T3324): bin max over the idle median + the event
    threshold of the run -- paging (regular) or one new connection?"""
    t_rel, idle = feat.get("t_rel_s"), feat.get("i_idle_med_ma")
    thr = feat.get("thr_rel_ma")
    if t_rel is None or idle is None or thr is None or not t3324:
        return None
    lim = idle + thr
    k0 = max(0, int((t_rel + t3324) / b.dt()))
    out, up = [], False
    for k in range(k0, len(b)):
        hi = b.mx(k) > lim
        if hi and not up:
            out.append(round(b.t(k), 1))
            if len(out) >= SPIKES_N:
                break
        up = hi
    return out


def _diag_none(modem):
    """The module did not sleep and answers -- what does it say?"""
    parts = []
    for c in ("AT+QPSMS?", "AT+CPSMS?", "AT+CEREG?", "AT+QCSCON?",
              'AT+QENG="servingcell"'):
        r = modem.at(c, wait=1.0, expect=None) or "-"
        a = " ".join(r.replace("OK", "").split())
        parts.append(a[:DIAG_NONE_ONE_B])
    return "|".join(parts)[:DIAG_NONE_B]


def _diag2(modem):
    """The module did not sleep and answers: does something keep it awake?
    Open sockets (AT+QISTATE?, TCP/IP AN 2.3.6), the MQTT network and
    connection of client 0 (AT+QMTOPEN? / AT+QMTCONN?, MQTT AN 3.2.2 /
    3.2.4), the GNSS engine (AT+QGPS?, GNSS AN 2.2.2). An answer without
    OK = null, never 0."""
    def ask(c):
        r = modem.at(c, wait=1.0, expect=None) or ""
        return r if "OK" in r else None
    out = {"sock": None, "mqtt_open": None, "mqtt_conn": None, "gps": None}
    r = ask("AT+QISTATE?")
    if r is not None:
        out["sock"] = sum(1 for ln in r.splitlines()
                          if ln.strip().startswith("+QISTATE:"))
    r = ask("AT+QMTOPEN?")
    if r is not None:
        out["mqtt_open"] = 1 if "+QMTOPEN:" in r else 0
    r = ask("AT+QMTCONN?")
    v = modem.payload(r, "+QMTCONN:") if r is not None else None
    if v:
        try:
            out["mqtt_conn"] = int(v.split(",")[1])
        except (IndexError, ValueError):
            pass
    r = ask("AT+QGPS?")
    v = modem.payload(r, "+QGPS:") if r is not None else None
    if v is not None:
        try:
            out["gps"] = 1 if int(v.split(",")[0]) else 0
        except ValueError:
            pass
    return out
