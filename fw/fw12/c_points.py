# c_points.py -- the points of mode C: gates, requests, edges, ACT_LOW.
# Role: the gates (Active 30 s, 320 h unit, ACT_LOW) from what is proven
#   on this board, the requests of the ladders, psm_guard(), the message
#   of one point (probe_msg), the classification of an edge (clamp /
#   default / any / variable) and of the ACT_LOW round, act_low_round()
#   with its sleeping point and watch.
# Does not: run the series (mode_c, c_run).
# Public: gates, gate_act_low, psm_guard, probe_msg, classify_edge,
#   act_low_round, act_requests, tau_requests, tau_max_safe, is_silent,
#   the edge and request constants; _nap, _put, _put_range.
# Called by: c_run, mode_c, mode_g (_nap), startup (checks), ble_cmd.
import time
from array import array

import config as cfg
import store
from mdm_power import PSM_DROP_MA
from mode_b import MEASURE_ACT_S, PSM_REG_TIMEOUT_S, REQ_TAU_S, _sleep_bailout
from report import base_msg
from timers import (T3324_UNITS, T3412_UNITS, clamp_of, dec_timer, enc_timer,
                    prev_act_below)
from util import log, tick


# --- mode C: request codes (bits written directly, a typo in seconds hides)
# There is NO "max" TAU edge any more (the old one was 320 h x 31 = 413
# days) and no 2 s Active edge: see the hard caps below.
PSM_TAU_EDGE = {"min": "01100001"}     # 2 s x 1, the smallest request
PSM_ACT_EDGE = {"max": "01011111"}     # 6 min x 31 = 11160 s, table max
TAU_MAX_START = "11000010"     # 320 h x 2 = 2 304 000 s = 26.7 d ("27 d")
TAU_MAX_CONFIRM = "11000011"   # 320 h x 3 = 3 456 000 s = 40 d
TAU_MAX_FALLBACK = "01011111"  # 10 h x 31 = 1 116 000 s (gate closed)
ACT_MIN_REQ = "00001111"       # 2 s x 15 = 30 s -- never less
ACT_MIN_CONFIRM = "00100001"   # 1 min x 1 = 60 s, ANOTHER unit
ACT_FLOOR_S = 30               # no T3324 request below this, ever --
#                                for a point that is CLOSED before it can
#                                sleep (the race of older firmware)
# ACT_LOW: 2 s x 1, the lowest non-zero T3324 (GPRS Timer 2). It
# never races: the point is LEFT to sleep and woken by PWRKEY (modes).
# "00000000" (0 s) is not sent -- BG95 and network behaviour unverified.
ACT_LOW_REQ = "00000001"
# Margin for the rest of the sequence (CPSMS=0 with read-back, CFUN=0).
PSM_ACT_MARGIN_S = 20

# A granted Active below this ends the PSM phase on the combo (the decision
# is on the GRANTED value). Derived, not typed: two numbers drift apart.
MIN_GRANTED_ACT_S = PSM_REG_TIMEOUT_S + PSM_ACT_MARGIN_S

# ---- mode C: range ladders --------------------------------------------------
# config.MEASURE_LEVEL: "full" = everything behind the gates, "stable" =
# gates closed (TAU max <= 12.9 d, no Active 30 s).
PROBE_SWEEP_ACT_S = 120       # Active of the TAU-min ladder (safe window)
# TAU of the Active-30 round: had the module slept after all, it wakes
# within hours, not days.
ACT_MIN_TAU_FILL_S = REQ_TAU_S
# ACT_LOW: the network's real minimum Active Time -- T3324 2 s
# (bg95.ACT_LOW_REQ), the LAST point of C. Its window to sleep (inactivity
# + 2 s: TMCZ NB 5.7 s, VF Cat-M 7 s) is shorter than any close (CPSMS=0 +
# CFUN=0 ~5 s + a late registration), so it does NOT race: the point
# SLEEPS on purpose and PWRKEY wakes it (the path of B). TAU as Active-30.
ACT_LOW_REQ_S = 2
ACT_LOW_SLACK_S = 30          # watch limit = inactivity + granted + this
# inactivity when C runs without P -- 65 s (the max of CZ is
# 20.9 s, a network with 30-60 s abroad would lose the point; the longer
# watch only reads the UART)
ACT_LOW_INACT_S = 65
# a granted Active this long leaves the point's close a safe window: no sleep
ACT_LOW_WATCH_MAX_S = MIN_GRANTED_ACT_S
ACT_LOW_QUIET_N = 30          # current evidence: 3 s of samples (10 Hz)
# stops of the series after which ACT_LOW is not run (safety, not answers)
ACT_LOW_STOPS = ("psm_disable_failed", "edrx_disable_failed", "plmn_drift")
# the sources that make a PSM value a NETWORK answer (QPSMS?
# values, +QPSMTIMER) -- only these enter the ranges of the summary
GRANT_OK_SRC = ("qpsms", "urc")


# =========================================================================
#  MODE C -- ranges the network allows
# =========================================================================
def act_requests():
    """Every Active Time [s] the firmware can send (checked at start)."""
    return (MEASURE_ACT_S, PROBE_SWEEP_ACT_S,
            dec_timer(PSM_ACT_EDGE["max"], T3324_UNITS),
            dec_timer(ACT_MIN_REQ, T3324_UNITS),
            dec_timer(ACT_MIN_CONFIRM, T3324_UNITS))


def tau_requests():
    """Every FIXED T3412 [s] the firmware can send. Ladder values derived
    at run time are capped in psm_point() as well."""
    return (REQ_TAU_S, ACT_MIN_TAU_FILL_S,
            dec_timer(PSM_TAU_EDGE["min"], T3412_UNITS),
            dec_timer(TAU_MAX_START, T3412_UNITS),
            dec_timer(TAU_MAX_CONFIRM, T3412_UNITS),
            dec_timer(TAU_MAX_FALLBACK, T3412_UNITS))


def tau_max_safe():
    """The WINDOW TO SLEEP decides, not the TAU length: the Active Time of
    the max ladder must be above the floor."""
    a = dec_timer(PSM_ACT_EDGE["max"], T3324_UNITS)
    return a is not None and a >= MIN_GRANTED_ACT_S


def gates():
    """The gates: {"tau320", "act30", "level"[, "why"]}. Both open only
    with MEASURE_LEVEL "full", PWRKEY and revive enabled, a PROVEN pulse
    wake-up (the only fallback when prevention fails) and a safe
    Active Time. A closed gate degrades, it never stops mode C."""
    level = getattr(cfg, "MEASURE_LEVEL", "stable")
    why = None
    if level != "full":
        why = "level_%s" % level
    elif not cfg.PWRKEY_ENABLED:
        why = "pwrkey_off"
    elif not cfg.REVIVE_ENABLED:
        why = "revive_off"
    elif not store.pwrkey_wake_ok():
        why = "no_wake_proof"
    elif not tau_max_safe():
        why = "act_unsafe"
    g = {"tau320": why is None, "act30": why is None, "level": level}
    if why:
        g["why"] = why
    return g


def gate_act_low(modem=None):
    """ACT_LOW gate: (open, why). The Active-30 gate AND
    cfg.ACT_LOW_ENABLED AND a PSM wake by PWRKEY proven by mode B on THIS
    board (health.json psm_wake, CPSMS=0 verified) AND the pulse budget
    . Kept out of gates() -- its keys are part of older tests/data."""
    g = gates()
    if not g["act30"]:
        return False, g.get("why") or "act30"
    if not getattr(cfg, "ACT_LOW_ENABLED", False):
        return False, "disabled"
    if not store.psm_wake_ok(cfg.BOARD_ID):
        return False, "no_psm_wake"
    ok = getattr(modem, "_pulse_ok", None)
    if ok is not None and not ok("pwrkey"):
        return False, "pulse_budget"
    return True, None


def psm_guard(r, allow_short=False):
    """May the PSM phase go on after this point? Returns (ok, why).
    A missing registration says nothing about the window (pitfall 57).
    allow_short: in the Active-30 round a short Active is the ANSWER."""
    r = r or {}
    if r.get("why") in ("psm_disable_failed", "edrx_disable_failed"):
        return False, r["why"]
    if not r.get("reg_ok") or allow_short:
        return True, None
    ga = r.get("granted_act_s")
    if ga is not None and ga < MIN_GRANTED_ACT_S:
        return False, "act_short"
    return True, None


def probe_msg(slot, plmn, rat, param, edge, req_bits, req_s, granted_s,
              r=None, why=None, skipped=False):
    """One range_probe message = one measuring point. A point without a
    registration (reg_timeout) or a skipped one has NO clamp: that is not
    an answer of the network (pitfall 97)."""
    m = base_msg(slot, "range_probe")
    m["plmn"] = plmn or "unknown"
    m["rat"] = rat
    m["param"] = param
    m["edge"] = edge
    m["req_bits"] = req_bits
    m["req_s"] = req_s
    r = r or {}
    if why or r.get("why"):
        m["why"] = why or r.get("why")
    if skipped:
        m["skipped"] = True            # third state: not measured
        return m
    m["reg_ok"] = bool(r.get("reg_ok"))
    if r.get("reg_ok") and r.get("why") not in ("grant_unconfirmed",
                                                 "psm_silent"):
        # an unconfirmed grant has NO clamp (not a network answer);
        # neither has a quiet floor without a grant
        m["clamp"] = clamp_of(req_s, granted_s)
        if granted_s is not None:
            m["granted_s"] = granted_s  # missing = not granted
    # where and how the point was measured
    for k in ("t_register_s", "earfcn"):
        if r.get(k) is not None:
            m[k] = r[k]
    how = r.get("how") or r.get("reg_how")
    if how:
        m["reg_jak"] = how
    if param.startswith("psm_"):
        # BOTH requests and BOTH granted values at every psm_* point, plus
        # the network's confirmation (AT+QPSMS?, +QPSMTIMER)
        for k in ("req_tau_s", "req_act_s", "granted_tau_s", "granted_act_s",
                  "granted_src", "bits_src", "nw_tau_s", "nw_act_s",
                  "timer_tau_s", "timer_act_s", "t_release_s", "disable_why",
                  "edrx_disable_why", "t_to_psm_s", "psm_by",
                  # ACT_LOW
                  "t_rel_s", "act_meas_s", "wake_by", "t_wake_answer_s",
                  "watch_s", "act_low_why",
                  # CEREG n=4 blind (legacy T3412)
                  "cereg_raw"):
            if r.get(k) is not None:
                m[k] = r[k]
        for k in ("nw_match", "timer_seen", "timer_match", "disable_ok",
                  "edrx_disable_ok", "cfun_ok", "nw_granted", "qpsms_ok",
                  "psm_entered", "edrx_pre_skip", "psm_silent",
                  "act_capped_by_tau", "cereg_blind", "tau_legacy"):
            if r.get(k) is not None:
                m[k] = bool(r[k])
    else:
        # raw granted code: Quectel and 3GPP tables differ on Cat-M
        for k in ("granted_edrx_bits", "granted_ptw_bits", "edrx_act_type"):
            if r.get(k) is not None:
                m[k] = r[k]
        if r.get("edrx_table_ambiguous"):
            m["edrx_table_ambiguous"] = True
    if r.get("diag"):
        m["diag"] = r["diag"]          # why no registration
    if r.get("lock"):
        m["lock"] = r["lock"]          # locked before the point
    return m


def is_silent(r):
    """A point "asleep" by the current only (pitfall 146) --
    no PSM POWER DOWN and no network grant (QPSMS? / +QPSMTIMER). Older code
    reported it as psm_entered with nw_granted True (TMCZ Cat-M);
    such a dict is read as silent too."""
    r = r or {}
    if r.get("why") == "psm_silent" or r.get("psm_silent"):
        return True
    return bool(r.get("psm_entered")) and r.get("psm_by") != "urc" \
        and r.get("granted_src") not in GRANT_OK_SRC


def _nap(seconds):
    """A pause of mode C: the radio is off between points, tick()."""
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < int(seconds * 1000):
        tick()
        time.sleep_ms(100)


def _same(a, b, tol=0.01):
    return a is not None and b is not None and abs(a - b) <= tol


def classify_edge(pts, edge):
    """eDRX cycle or PTW at one edge. pts = [(req, granted)] of the
    edge point and the optional confirmation point one code inside.
      edge point exact          -> the table limit, mode "any"
      both -> the same X        -> "clamp", verified
      confirmation exact        -> "default" (the edge got a default),
                                   the confirmation value is the limit
      anything else             -> unverified / "variable"
    Returns {"s", "mode", "bound", "verified"[, "default_s"]}."""
    pts = [p for p in pts if p[0] is not None]
    if not pts:
        return {"mode": "unknown"}
    r0, g0 = pts[0]
    if g0 is None:
        return {"mode": "rejected"}
    if _same(g0, r0):
        return {"s": r0, "mode": "any", "bound": "eq", "verified": True}
    if (g0 < r0) if edge == "min" else (g0 > r0):
        return {"s": g0, "mode": "variable", "verified": False}
    if len(pts) < 2 or pts[1][1] is None:
        return {"s": g0, "mode": "clamp", "bound": "eq", "verified": False}
    r1, g1 = pts[1]
    if _same(g1, g0):
        return {"s": g0, "mode": "clamp", "bound": "eq", "verified": True}
    if _same(g1, r1):
        return {"s": r1, "mode": "default", "bound": "eq", "verified": True,
                "default_s": g0}
    return {"s": g0, "mode": "variable", "verified": False}


def _put(blk, prefix, c):
    """Classification c into a summary block under prefix (no nulls)."""
    blk[prefix + "_mode"] = c["mode"]
    if c.get("s") is not None:
        blk[prefix + "_s"] = c["s"]
    if c.get("bound"):
        blk[prefix + "_bound"] = c["bound"]
    if c.get("verified") is not None:
        blk[prefix + "_verified"] = bool(c["verified"])
    if c.get("default_s") is not None:
        blk[prefix + "_default_s"] = c["default_s"]


def _put_range(blk, prefix, pairs):
    """The grants (and the requests) of a variable edge as numbers;
    the bridge writes "17-25 min pro 2 s-16 min - promenlive"."""
    gs = [g for _r, g in pairs if g is not None]
    rs = [r for r, _g in pairs if r is not None]
    if not gs:
        return
    blk[prefix + "_lo_s"] = min(gs)
    blk[prefix + "_hi_s"] = max(gs)
    if rs:
        blk[prefix + "_req_lo_s"] = min(rs)
        blk[prefix + "_req_hi_s"] = max(rs)


def classify_act_low(g, below=None, g_below=None, req_s=ACT_LOW_REQ_S):
    """ACT_LOW classification -- pure. g = granted Active of the
    2 s request; below = (s, bits) one code below g (prev_act_below), g_below
    = its grant (None = not asked / no answer).
      2 -> 2                  "<= 2 s", verified (0 s is never asked)
      2 -> X, 2 < X < 30      clamp; X - 1 code -> X proves the minimum by
                              granularity (pitfall 101); when that code is
                              the 2 s request itself the first point proves
                              it; another answer -> variable
      2 -> 30                 = 30 s, verified (Active-30 asked 30 already)
      2 -> X > 30 (or < 2)    variable, not verified
    None when g is None (the Active-30 round stays)."""
    if g is None:
        return None
    if g == req_s:
        return {"s": g, "mode": "any", "bound": "le", "verified": True}
    if req_s < g < ACT_FLOOR_S:
        c = {"s": g, "mode": "clamp", "bound": "eq", "verified": False}
        if below is None or below[0] <= req_s:
            c["verified"] = True
        elif g_below == g:
            c["verified"] = True
        elif g_below is not None:
            c["mode"] = "variable"
        return c
    if g == ACT_FLOOR_S:
        return {"s": g, "mode": "clamp", "bound": "eq", "verified": True}
    return {"s": g, "mode": "variable", "verified": False}


def _act_low_watch(ctx, t_on, limit_s, ga):
    """ACT_LOW: wait PASSIVELY for the module to fall asleep. The UART is
    only READ (pitfall 75); every read books PSM POWER DOWN, +QCSCON: 1,0
    and +QPSMTIMER (At._rx_seen). Asleep = PSM POWER DOWN after the radio
    went on ("urc"), or without the URC 3 s of quiet current >= PSM_DROP_MA
    below the AWAKE reference of cycle A ("current"; connected -> idle
    is never a drop below it). The limit grows to release + granted +
    ACT_LOW_SLACK_S once the release is seen. One array of 30 floats, no
    list (pitfall 142). Returns (by or None, watch_s)."""
    modem, meter = ctx["modem"], ctx.get("meter")
    n = ACT_LOW_QUIET_N
    ring = array("f", bytes(4 * n))
    k = 0
    ref = getattr(modem, "i_ref_ma", None)
    t0 = time.ticks_ms()
    by = None
    while True:
        modem.urc_lines()
        d = modem.psm_down_at
        if d is not None and (t_on is None or time.ticks_diff(d, t_on) >= 0):
            by = "urc"
            break
        if meter is not None and ref is not None:
            try:
                ring[k % n] = meter.sample() * 1000.0
                k += 1
            except Exception:
                pass
            if k >= n:
                m = sum(ring) / n
                if max(ring) < m + 15 and ref - m >= PSM_DROP_MA:
                    by = "current"
                    break
        el = time.ticks_diff(time.ticks_ms(), t0) / 1000.0
        lim = limit_s
        rel = modem.rrc_rel_at
        if rel is not None and time.ticks_diff(rel, t0) >= 0:
            lim = max(lim, time.ticks_diff(rel, t0) / 1000.0 + ga
                      + ACT_LOW_SLACK_S)
        if el >= lim:
            break
        tick()
        time.sleep_ms(100)
    return by, round(time.ticks_diff(time.ticks_ms(), t0) / 1000.0, 1)


def act_low_failed(r):
    """Why an ACT_LOW point failed (None = fine): the wake needed revive or
    did not happen, CPSMS=0 was not verified (pitfall 143). An
    act_low_blind point (the registration not seen while CEREG n=4 was
    blind) closed by a revive that WORKED is not a failure -- no skip."""
    if r.get("why") == "act_low_blind" and r.get("wake_by") != "failed" \
            and r.get("disable_why") != "revived_fail":
        return None
    if r.get("why") == "psm_disable_failed":
        return "psm_disable_failed"
    if r.get("wake_by") in ("revive", "failed"):
        return "wake_" + r["wake_by"]
    if r.get("disable_why") in ("revived_ok", "revived_fail"):
        return r["disable_why"]
    return None


def act_low_point(ctx, tau_b, act_b, inact_s):
    """ONE ACT_LOW point. keep_if_granted="act_low": a grant
    (QPSMS? or a lost QPSMS? read) leaves the point OPEN -- PSM armed,
    radio on, the module may sleep. Then the passive watch (limit =
    inactivity + granted Active + 30 s), PWRKEY (revive when it does not
    answer), CPSMS=0 FIRST and verified by reading (granted Active 2 s:
    nothing in between), eDRX off, radio off (psm_point_close), and only
    then init() (a PSM wake restarts the AT layer, pitfall 121).
    Measured: t_rel_s (radio on -> +QCSCON: 1,0), t_to_psm_s (radio on ->
    PSM POWER DOWN), act_meas_s = PSM - release (the granted Active by
    time), wake_by, t_wake_answer_s, watch_s. A grant >= ACT_LOW_WATCH_MAX_S
    is closed at once (a safe window, no sleep). Not slept within the
    limit: closed like Active-30, why "no_psm" (the grant stands)."""
    modem = ctx["modem"]
    r = modem.probe_psm(tau_b, act_b, PSM_REG_TIMEOUT_S, diag_pre=False,
                        keep_if_granted="act_low")
    if not r.get("open"):
        if r.get("cereg_blind") and r.get("how") not in ("urc", "cereg",
                                                         "cgatt"):
            # CEREG n=4 blind and the attach not seen in time
            # (seen on 23003/catm) -- closed safely as before, a reason of
            # its own, not a failure of the combo
            r["why"] = "act_low_blind"
        return r
    t_on = r.get("t_on")
    ga = r.get("granted_act_s")
    if ga is not None and ga >= ACT_LOW_WATCH_MAX_S:
        log("C: ACT_LOW granted Active %s s -- a safe window, closed at once"
            % ga)
        r = modem.psm_point_close(r)
        r["act_low_why"] = "act_long"
        return r
    lim = (inact_s or ACT_LOW_INACT_S) + (ga or 0) + ACT_LOW_SLACK_S
    log("C: ACT_LOW %s granted (%s, Active %s s) -- the module may sleep; "
        "watching up to %d s, UART read-only"
        % (act_b, r.get("granted_src"), ga, lim))
    by, r["watch_s"] = _act_low_watch(ctx, t_on, lim, ga or 0)
    # +QPSMTIMER during the watch confirms a grant QPSMS? did not
    lt = modem.last_psm_timer
    if lt and not r.get("timer_seen") and (
            t_on is None or time.ticks_diff(lt[2], t_on) >= 0):
        r.update({"timer_seen": True, "timer_tau_s": lt[0],
                  "timer_act_s": lt[1]})
    rel, down = modem.rrc_rel_at, modem.psm_down_at
    if rel is not None and t_on is not None \
            and time.ticks_diff(rel, t_on) >= 0:
        r["t_rel_s"] = round(time.ticks_diff(rel, t_on) / 1000.0, 1)
    if by:
        t_w = time.ticks_ms()
        w = {}
        try:
            w = modem.psm_wake(init=False)
        except Exception as e:
            log("C: !! ACT_LOW psm_wake: %r" % (e,))
        if w.get("ok"):
            r["wake_by"] = "pwrkey"
            r["t_wake_answer_s"] = w.get("t_wake_answer_s")
        else:
            rv = modem.revive("act_low")
            r["wake_by"] = "revive" if rv.get("ok") else "failed"
            if rv.get("ok"):
                r["t_wake_answer_s"] = round(
                    time.ticks_diff(time.ticks_ms(), t_w) / 1000.0, 1)
        modem._psm_entered(r, by, t_on)
        if by == "urc" and rel is not None and down is not None \
                and time.ticks_diff(down, rel) >= 0:
            r["act_meas_s"] = round(time.ticks_diff(down, rel) / 1000.0, 1)
    r = modem.psm_point_close(r)          # CPSMS=0 verified, radio off
    if r.get("disable_why") == "revived_ok" and not r.get("wake_by"):
        r["wake_by"] = "revive"            # it slept, the close found it
    if r.get("wake_by") in ("pwrkey", "revive"):
        modem.init(pulse=False)            # radio off: no PSM any more
        if getattr(modem, "_ca", None):
            modem.tls_setup(modem._ca)
    if not by and not r.get("psm_entered") and r.get("why") == "ok":
        r["why"] = "no_psm"
    log("C: ACT_LOW %s -> Active %s s, %s (wake %s, measured %s s, watch "
        "%s s)" % (act_b, r.get("granted_act_s"), r.get("why"),
                   r.get("wake_by"), r.get("act_meas_s"), r.get("watch_s")))
    return r


def act_low_round(run):
    """The ACT_LOW round of a run of C (run = mode_c.CRun): at most once per
    run, no retry. 2 s -> X; for 2 < X < 30 one confirmation one code below
    X (the same sleeping path). act_min_* of the summary come from the
    LOWEST valid point (the Active-30 values stay as act30_*). A closed gate
    sends no point (gates.act_low = False + act_low_why); a skipped combo or
    a series that cannot carry it sends a skipped point with why. Returns
    the why of a failure (the combo is then off for ACT_LOW_SKIP_S) or
    None."""
    ctx, rat, plmn0, gt = run.ctx, run.rat, run.plmn0, run.gt
    psm, msgs, skip, answer = run.psm, run.msgs, run.skip, run.answer
    modem = ctx["modem"]
    ok_g, why_g = gate_act_low(modem)
    gt["act_low"] = ok_g
    if why_g:
        gt["act_low_why"] = why_g
    if not ok_g:
        log("C: ACT_LOW gate closed (%s) -- no point" % why_g)
        return None
    key = "%s/%s" % (plmn0, rat)
    why = None
    if run.why in ACT_LOW_STOPS:
        why = run.why
    elif psm.get("why") == "not_granted":
        why = "not_granted"            # the combo grants no PSM
    elif not run.answered:
        why = "no_answer"
    elif store.act_low_skip(key, cfg.ACT_LOW_SKIP_S):
        why = "act_low_skip"
    if why:
        log("C: ACT_LOW not run (%s)" % why)
        skip("psm_act", "min", ACT_LOW_REQ, ACT_LOW_REQ_S, why)
        msgs[-1]["act_low"] = True
        psm["act_low_why"] = why
        return None
    tau_b = enc_timer(ACT_MIN_TAU_FILL_S, T3412_UNITS)
    inact = ctx.get("inact_s")
    fail = [None]

    def low(act_b):
        return _act_low_one(run, key, tau_b, inact, fail, act_b)

    r1, dr = low(ACT_LOW_REQ)
    ok1, g1 = answer(r1, "granted_act_s")
    psm["act_low_why"] = "plmn_drift" if dr else (
        r1.get("act_low_why") or r1.get("why") or "unknown")
    for k, sk in (("act_meas_s", "act_low_meas_s"),
                  ("wake_by", "act_low_wake_by"),
                  ("t_rel_s", "act_low_t_rel_s"),
                  ("t_to_psm_s", "act_low_t_to_psm_s")):
        if r1.get(k) is not None:
            psm[sk] = r1[k]
    if dr or not ok1 or g1 is None:
        log("C: ACT_LOW without a grant (%s) -- the Active-30 result stays"
            % psm["act_low_why"])
        return fail[0]
    psm["act_low_granted_s"] = g1
    below = prev_act_below(g1)
    g2 = None
    if ACT_LOW_REQ_S < g1 < ACT_FLOOR_S and below \
            and below[0] > ACT_LOW_REQ_S:
        ok_p = getattr(modem, "_pulse_ok", None)
        if fail[0] or run.stopped:
            log("C: ACT_LOW confirmation not run (%s)"
                % (fail[0] or run.why))
        elif ok_p is not None and not ok_p("pwrkey"):
            log("C: ACT_LOW confirmation not run (pulse budget)")
            psm["act_low_conf_why"] = "pulse_budget"
        else:
            r2, dr2 = low(below[1])
            ok2, g2x = answer(r2, "granted_act_s")
            if ok2 and not dr2:
                g2 = g2x
            psm["act_low_conf_why"] = "plmn_drift" if dr2 else r2.get("why")
    c = classify_act_low(g1, below, g2)
    # the Active-30 round stays as act30_*, act_min_* = the lowest point
    for k in [k for k in psm if k.startswith("act_min_")]:
        psm["act30_" + k[8:]] = psm.pop(k)
    _put(psm, "act_min", c)
    log("C: Active min (ACT_LOW): %s" % (c,))
    return fail[0]


def _act_low_one(run, key, tau_b, inact, fail, act_b):
    """One ACT_LOW point, armed; an exception must not leave the module
    asleep (pitfall 142). Its message, the counters of the run, the first
    failure -> fail[0] (+ the skip mark of the combo). Returns (r, drift)."""
    ctx, slot, rat = run.ctx, run.slot, run.rat
    plmn0, msgs = run.plmn0, run.msgs
    drift_of, stop, count_psm = run.drift_of, run.stop, run.count_psm
    modem = ctx["modem"]
    store.arm("psm:%s:act_low/%s" % (rat, act_b))
    done = False
    try:
        r = act_low_point(ctx, tau_b, act_b, inact)
        done = True
    finally:
        if not done:
            # pitfall 142: an exception must not leave it asleep
            try:
                store.act_low_skip_mark(key, "exception")
            except Exception:
                pass
            _sleep_bailout(modem)
    store.disarm()
    run.n += 1
    if r.get("why") in ("ok", "no_psm") and not r.get("psm_entered"):
        if r.get("nw_granted") is False and r.get("qpsms_ok") \
                and not r.get("timer_seen"):
            r["why"] = "not_granted"
        elif r.get("granted_src") == "unconfirmed":
            r["why"] = "grant_unconfirmed"
    dr = drift_of(r)
    ng = r.get("why") in ("not_granted", "grant_unconfirmed",
                          "act_low_blind")
    m = probe_msg(slot, plmn0, rat, "psm_act", "min", act_b,
                  dec_timer(act_b, T3324_UNITS),
                  None if ng else r.get("granted_act_s"), r,
                  "plmn_drift" if dr else None)
    m["act_low"] = True
    msgs.append(m)
    if dr:
        m["inconclusive"] = True
        m["plmn_at_point"] = dr
        stop("plmn_drift")
    if r.get("reg_ok"):
        run.answered += 1
    count_psm(r)
    f = act_low_failed(r)
    if f and not fail[0]:
        fail[0] = f
        store.act_low_skip_mark(key, f)
    if r.get("why") == "psm_disable_failed":
        stop("psm_disable_failed")
    return r, dr
