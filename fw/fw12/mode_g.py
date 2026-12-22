# mode_g.py -- mode G: the position, XTRA and the GNSS leak.
# Role: gnss_g() -- a fix on the allowed RATs (radio off for GNSS), the
#   sky report and QuecLocator without one; XTRA refresh; the position
#   block of the messages; the GNSS leak: the engine on outside G, found by
#   AT+QGPS? in A or by an A window far above the combo's reference ->
#   QGPSEND, CFUN cycle; GNSS_STATE (RAM) and its copy on the flash.
# Does not: decide when G is due (plan, rotation).
# Public: gnss_g, gnss_block, gnss_restore, gnss_reloc_due,
#   gnss_leak_check, a_ref_add, a_ref_ma, GNSS_STATE, XTRA_*, GNSS_RATS.
# Called by: rotation.run_mode (G), mode_a, mode_p, ble_cmd, app.
import json
import time

import config as cfg
import sleepdet
import store
from atparse import qeng_serving
from c_points import _nap
from report import base_msg, label_msg
from util import age_s, log, median, now_epoch, tick


# ---- GNSS -----------------------------------------------------------------
# GNSS SPOILS ENERGY MEASUREMENTS (tens of mA) -- own mode G, own window.
GNSS_FIX_TIMEOUT_S = 120
GNSS_CONFIG = None
# BG95 cannot run WWAN and GNSS together; on NB-IoT no fix comes (shared Rx
# chain). Mode G is planned into a Cat-M slot; elsewhere straight to API.
GNSS_RATS = ("catm",)
XTRA_ENABLED = True
XTRA_RATS = ("catm",)
XTRA_FILE_SIZE = None
XTRA_MIN_VALID_MIN = 60
XTRA_DL_TIMEOUT_S = 45
# after a G with an XTRA that is not valid, AT+QGPS? once more
# this long after QGPSEND (behind the module's own 35 s XTRA timer; once
# it downloaded XTRA after our QGPSEND and started the engine by itself)
GNSS_LATE_CHECK_S = 60
GNSS_WEAK_SATS = 5            # a fix from fewer satellites is "fix_weak"


# Last position; try_t, t and fix are mirrored in health.json (mode G stays
# once a day across restarts, gnss_restore()).
GNSS_STATE = {"fix": None, "t": 0, "try_t": 0, "in_window": False,
              "e_mj": 0.0, "fail": None, "fails": 0, "xtra_min": None,
              # engines found ON outside G (since boot), the
              # ticks of the last QGPSEND of G
              "leaks": 0, "off_t": None,
              # the cell of the fix, the TAC per combo seen since
              # (adopted on the first visit), the move found, the G of it
              "cell": None, "cells": {}, "moved": None, "reloc_g": False,
              "cellids": {}, "cand": {}, "tac_flips": 0,
              # leaks found by the CURRENT (AT+QGPS? said 0)
              "leaks2": 0}

# a new place = no old position in the data. The TAC differs per
# operator AND RAT at one place (measured: TMCZ NB, TMCZ Cat-M and VF NB
# all differ) -> compared per COMBO; the MCC of any combo. A fix not confirmed
# by the cell (no TAC known) goes out at most GNSS_BLOCK_MAX_AGE_S old.
GNSS_BLOCK_MAX_AGE_S = 6 * 3600
TAC_FLIP_B = 200               # net.tac_flip at most
GNSS_RELOC_MIN_S = 2 * 3600   # a move -> G, not sooner than this after the last
# after G on TMCZ Cat-M the current stayed +54 mA (4., 16., 28.
# 10.) while AT+QGPS? said 0 -- the CURRENT decides
# idle / A window above the combo reference (20 mA on the dev kit)
GNSS_LEAK_MA = sleepdet.sensor_ma("gnss_leak")
GNSS_LEAK_WATCH_S = 60        # passive idle median after G
GNSS_LEAK_RECHECK_S = 30      # after each remedy step
A_REF_N = 5                   # A windows per combo kept for the reference
# below = no awake module, an empty window (25 mA on the dev kit)
A_REF_MIN_MA = sleepdet.sensor_ma("a_ref_min")
A_REF = {}                    # combo -> recent i_avg_ma of clean A windows
GLEAK_DIAG_B = 200
GLEAK_DIAG = ("AT+QGPS?", 'AT+QGPSCFG="priority"', 'AT+QGPSCFG="autogps"',
              'AT+QGPSCFG="xtra_info"', "AT+QGPSXTRADATA?",
              "AT+QGPSXTRATIME?", "AT+CEREG?", "AT+QCSCON?")


# =========================================================================
#  MODE G -- position. Once a day; on failure a message + API.
# =========================================================================
def xtra_refresh(modem, rat):
    """Make sure a valid XTRA file exists. Returns the XTRA status dict
    (Gnss.xtra_status). Without assistance one FAILED try costs ~285 J
    (with XTRA ~13 J). st["dl"] says what happened to the
    download -- a fix once ran without XTRA and nobody knew why:
    {"dl_tried", "dl_ok", "dl_s", "why" (valid / rat / ok / no_urc /
    dl_err_<n> / still_old), "dur_min", "age_before_h"}."""
    if not XTRA_ENABLED:
        return {}
    st = modem.xtra_status()
    left = st.get("left_min")
    dl = {"dl_tried": False}
    if st.get("age_h") is not None:
        dl["age_before_h"] = st["age_h"]
    if st.get("dur_min") is not None:
        dl["dur_min"] = st["dur_min"]
    if left is not None and left >= XTRA_MIN_VALID_MIN:
        dl["why"] = "valid"
        st["dl"] = dl
        return st
    if rat not in XTRA_RATS:
        # 24 kB in the module's own 35 s over a narrow NB carrier: no
        log("G: XTRA not downloaded on %s, %s min left" % (rat, left))
        dl["why"] = "rat"
        st["dl"] = dl
        return st
    log("G: downloading XTRA (%s min left, threshold %d min)"
        % (left, XTRA_MIN_VALID_MIN))
    t0 = time.ticks_ms()
    st = modem.xtra_download(XTRA_DL_TIMEOUT_S)
    res = getattr(modem, "last_xtra_dl", None) or {}
    ok = (st.get("left_min") or 0) >= XTRA_MIN_VALID_MIN
    dl["dl_tried"] = True
    dl["dl_ok"] = ok
    dl["dl_s"] = round(time.ticks_diff(time.ticks_ms(), t0) / 1000.0, 1)
    if ok:
        dl["why"] = "ok"
    elif res.get("err") not in (0, None):
        dl["why"] = "dl_err_%s" % res["err"]
    elif res.get("urc") is None:
        dl["why"] = "no_urc"
    else:
        dl["why"] = "still_old"         # URC ok, the status did not change
    if st.get("dur_min") is not None:
        dl["dur_min"] = st["dur_min"]
    if not ok:
        log("G: XTRA not available (%s) -- fix without assistance"
            % dl["why"])
    st["dl"] = dl
    return st


def gnss_fix(modem, meter, rat):
    """Receiver on, wait for a fix, receiver off. Returns (fix, fail)."""
    xst = xtra_refresh(modem, rat)
    GNSS_STATE["xtra_dl"] = xst.get("dl")
    xtra_min = xst.get("left_min")
    xtra_ok = bool(xtra_min and xtra_min > 0)
    log("G: looking for a fix (timeout %d s, XTRA %s)..."
        % (GNSS_FIX_TIMEOUT_S, ("%d min" % xtra_min) if xtra_ok else "no"))
    e0 = meter.e_mj
    t0 = time.ticks_ms()
    if not modem.gnss_on(GNSS_CONFIG):
        log("G: receiver did not start")
        return None, {"why": "gnss_off"}
    sky = {}
    fix = None
    try:
        fix = modem.gnss_fix(GNSS_FIX_TIMEOUT_S)
        if fix is None:
            # read the sky BEFORE switching off (GSV stops after QGPSEND)
            try:
                sky = modem.gnss_sky()
            except Exception as e:
                log("G: GSV read failed:", e)
    finally:
        # ALWAYS off, even on error -- and VERIFIED
        off = modem.gnss_off()
        GNSS_STATE["off_t"] = time.ticks_ms()
    if not off.get("off_ok"):
        log("G: !! GNSS still ON after QGPSEND (%d reads)"
            % off.get("off_tries", 0))
    e_fix = round(meter.e_mj - e0, 1)
    t_try = round(time.ticks_diff(time.ticks_ms(), t0) / 1000, 1)
    GNSS_STATE["try_t"] = now_epoch()
    GNSS_STATE["in_window"] = True
    GNSS_STATE["e_mj"] += e_fix
    GNSS_STATE["xtra_min"] = xtra_min
    if fix is None:
        fail = {"t_try_s": t_try, "e_try_mj": e_fix, "xtra": xtra_ok}
        fail.update(sky)
        fail.update(off)
        # best_cn0 == 0 = the antenna receives nothing (indoors)
        if sky:
            fail["why"] = ("no_signal" if not sky.get("best_cn0")
                           else "weak_signal")
        else:
            fail["why"] = "timeout"
        GNSS_STATE["fail"] = fail
        GNSS_STATE["fails"] = GNSS_STATE.get("fails", 0) + 1
        log("G: no fix in %.0f s (%.0f mJ) -- seen %s sat, strong %s, best "
            "C/N0 %s dB-Hz (%d. failure in a row)"
            % (t_try, e_fix, sky.get("sats_view"), sky.get("sats_strong"),
               sky.get("best_cn0"), GNSS_STATE["fails"]))
        return None, fail
    fix["e_fix_mj"] = e_fix
    fix["src"] = "gnss"
    fix["xtra"] = xtra_ok
    fix.update(off)
    if fix.get("sats") is not None and fix["sats"] < GNSS_WEAK_SATS:
        # seen: 4 satellites, ~140 m off, altitude 131 m instead of ~300,
        # while hdop said 9 m -- kept, but flagged
        fix["fix_weak"] = True
    if xtra_ok and xst.get("age_h") is not None:
        fix["xtra_age_h"] = xst["age_h"]      # GNSS AN 2.2.9
    GNSS_STATE["fix"] = fix
    GNSS_STATE["fail"] = None
    GNSS_STATE["fails"] = 0
    GNSS_STATE["t"] = now_epoch()
    log("G: fix %.5f, %.5f (hdop %.1f, %s sat) in %.1f s, %.0f mJ, XTRA=%s"
        % (fix["lat"], fix["lon"], fix.get("hdop", -1), fix.get("sats", "?"),
           fix.get("t_fix_s", -1), e_fix, fix["xtra"]))
    return fix, None


def gnss_block(net=None, combo=None, modem=None):
    """gnss block for telemetry, or None (no fix = no block: a zero would
    look like a position in the Gulf of Guinea). Only the position and its
    age (+ hdop: the bridge turns it into geo.acc_m). The fix details went
    out once in gnss_fix -- copied into 144 telemetries a day they were
    constants (sats, src, xtra, xtra_age_h). With the serving
    cell (net, combo) NO block after a move (MCC, or the TAC of this combo
    changed); a fix the cell cannot confirm only up to GNSS_BLOCK_MAX_AGE_S;
    cell_ok = the cell confirms it (the bridge takes it at any age)."""
    fix = GNSS_STATE["fix"]
    if not fix:
        return None
    w = gnss_where(net, combo, modem) if net is not None else None
    if w is False:
        return None
    a = age_s(GNSS_STATE["t"])
    if not w and a is not None and a > GNSS_BLOCK_MAX_AGE_S:
        return None
    out = dict([(k, fix[k]) for k in ("lat", "lon", "hdop")
                if fix.get(k) is not None])
    if a is not None:
        out["age_s"] = a
    if w:
        out["cell_ok"] = True
    return out


def _geo():
    return {"cell": GNSS_STATE["cell"], "cells": GNSS_STATE["cells"],
            "moved": GNSS_STATE["moved"], "reloc_g": GNSS_STATE["reloc_g"]}


def _geo_save():
    store.gnss_save(GNSS_STATE["try_t"], GNSS_STATE["t"], GNSS_STATE["fix"],
                    _geo())


def gnss_where(net, combo, modem=None):
    """Is the node where the fix was? True = the cell says so, False =
    it moved (remembered until the next fix), None = cannot tell. The TAC
    of a combo first seen after the fix is ADOPTED (at most one rotation
    round later -- a move in between shows on the next combo)."""
    cell = GNSS_STATE.get("cell")
    if not GNSS_STATE["fix"] or not cell:
        return None
    if GNSS_STATE["moved"]:
        return False
    plmn, tac = (net or {}).get("oper"), (net or {}).get("tac")
    if plmn and cell.get("plmn") and plmn[:3] != cell["plmn"][:3]:
        _moved("mcc %s -> %s" % (cell["plmn"][:3], plmn[:3]))
        return False
    if not plmn or not tac or not combo:
        return None
    old = GNSS_STATE["cells"].get(combo)
    if old is None:
        GNSS_STATE["cells"][combo] = tac
        if net.get("cellid"):
            GNSS_STATE["cellids"][combo] = net["cellid"]
        _geo_save()
        return True
    if old != tac:
        if not getattr(cfg, "RELOC_STRICT", True):
            _moved("tac %s %s -> %s" % (combo, old, tac))
            return False
        return _tac_change(net, combo, old, tac, modem)
    GNSS_STATE["cand"].pop(combo, None)
    return True


def _tac_change(net, combo, old, tac, modem):
    """A TAC other than the stored one. The SAME cell (cellid) is never a
    move: the TAC flips on one cell (A001 <-> A003 inside a building) ->
    net.tac_flip + ops.tac_flips. Another cell is a move only when a
    second combo confirms its own TAC change within RELOC_CONFIRM_S (one
    rotation round); until then None (cannot tell)."""
    cell = GNSS_STATE.get("cell") or {}
    cid = GNSS_STATE["cellids"].get(combo) or (
        cell.get("cellid") if cell.get("combo") == combo else None)
    if net.get("cellid") and cid == net["cellid"]:
        _tac_flip(net, old, tac, modem)
        return True
    now = now_epoch()
    win = getattr(cfg, "RELOC_CONFIRM_S", 8 * 3600)
    cand = GNSS_STATE["cand"]
    other = [k for k in sorted(cand) if k != combo and 0 <= now - cand[k]
             <= win]
    if other:
        _moved("tac %s %s -> %s, confirmed by %s" % (combo, old, tac,
                                                     other[0]))
        return False
    cand[combo] = now
    log("G: TAC %s %s -> %s on another cell -- a move only when a second "
        "combo confirms it" % (combo, old, tac))
    return None


def _tac_flip(net, old, tac, modem):
    """The same cell reports another TAC: the raw +CEREG of this cycle and
    the TAC of AT+QENG="servingcell" (QuecCell AN 2.3, sent only here) --
    the same TAC in both = the network changes it, another = the module
    returns a stale one."""
    GNSS_STATE["tac_flips"] += 1
    f = {"from": old, "to": tac}
    raw = getattr(modem, "last_cereg_raw", None) if modem else None
    if raw:
        f["cereg"] = modem.payload(raw, "+CEREG:")
    if modem is not None:
        q = qeng_serving(modem.at('AT+QENG="servingcell"', wait=1.0,
                                  expect=None))
        if q and q.get("tac"):
            f["qeng_tac"] = q["tac"]
    while len(json.dumps(f)) > TAC_FLIP_B and f.get("cereg"):
        f["cereg"] = f["cereg"][:-10]
    net["tac_flip"] = f                 # net IS msg["net"] in cycle A
    log("G: TAC %s -> %s on the same cell %s -- not a move (%s)"
        % (old, tac, net.get("cellid"), f.get("qeng_tac")))


def _moved(why):
    GNSS_STATE["moved"] = why
    GNSS_STATE["reloc_g"] = False
    log("G: the node MOVED (%s) -- no old position in the data, a new fix "
        "is due (D1)" % why)
    _geo_save()


def gnss_reloc_due(now=None):
    """G due outside the 24 h period -- once per move, not sooner than
    GNSS_RELOC_MIN_S after the last try (border cells)."""
    if not (GNSS_STATE["fix"] and GNSS_STATE["moved"]) \
            or GNSS_STATE["reloc_g"]:
        return False
    now = now_epoch() if now is None else now
    t = GNSS_STATE.get("try_t") or 0
    return not t or now - t >= GNSS_RELOC_MIN_S or now < t


def _fix_cell(net, combo):
    """A new fix -- its cell, the per-combo TACs start again."""
    GNSS_STATE["cell"] = dict([(k, v) for k, v in (
        ("plmn", net.get("oper")), ("tac", net.get("tac")),
        ("cellid", net.get("cellid")), ("combo", combo)) if v])
    GNSS_STATE["cells"] = {combo: net["tac"]} if net.get("tac") else {}
    GNSS_STATE["cellids"] = {combo: net["cellid"]} if net.get("cellid") \
        else {}
    GNSS_STATE["cand"] = {}
    GNSS_STATE["moved"] = None
    GNSS_STATE["reloc_g"] = False


def a_ref_add(combo, ia):
    if ia < A_REF_MIN_MA:
        return
    v = A_REF.setdefault(combo, [])
    v.append(round(ia, 1))
    del v[:-A_REF_N]


def a_ref_ma(combo, modem):
    """The reference of a combo -- the median of its last clean A
    windows (>= 3), else the sliding mean of all A windows."""
    v = A_REF.get(combo) or []
    if len(v) >= 3:
        return median(v)
    r = getattr(modem, "i_ref_ma", None)
    return r if r is not None and r >= A_REF_MIN_MA else None


def idle_median(ctx, seconds):
    """The median current (mA) of `seconds` of passive sampling at 10
    Hz in 0.5 s bins (UART read only, tick() per bin). None without
    samples. Small bins of its own -- never the pool."""
    modem, meter = ctx["modem"], ctx["meter"]
    b = sleepdet.Bins(500, int(seconds * 2) + 4, pool=False)
    t0 = time.ticks_ms()
    while True:
        el = time.ticks_diff(time.ticks_ms(), t0)
        if el >= seconds * 1000:
            break
        try:
            if b.add(el, meter.sample() * 1000.0):
                tick()
                modem.urc_lines()
        except Exception:
            pass
        time.sleep_ms(100)
    b.close()
    return sleepdet.bins_median(b)


def gnss_leak_diag(modem):
    """What the module says about GNSS / XTRA / radio (GNSS AN
    2.2.1.10-13, 2.2.2, 2.2.7-8) -- raw, short, once per suspicion."""
    out = []
    for c in GLEAK_DIAG:
        r = modem.at(c, wait=0.5, expect=None) or "-"
        a = " ".join(r.replace("OK", "").replace("+QGPSCFG: ", "").split())
        out.append(a[:40])
    return "|".join(out)[:GLEAK_DIAG_B]


def gnss_leak_check(ctx, combo, src, i_now=None):
    """GNSS left drawing current while AT+QGPS? says 0 (TMCZ Cat-M after
    G, three times: +54 mA for 90 min, ~1.5 kJ). The idle median
    against the combo reference; above it by GNSS_LEAK_MA: diagnostics,
    QGPSEND again, then a CFUN cycle (~4 J). The result goes into the next
    telemetry (ops.gnss_leak2, leak_*). Returns it or None."""
    modem = ctx["modem"]
    ref = a_ref_ma(combo, modem)
    if ref is None:
        return None
    modem.wait_rrc_idle(30)
    i0 = idle_median(ctx, GNSS_LEAK_WATCH_S) if i_now is None else i_now
    if i0 is None or i0 - ref <= GNSS_LEAK_MA:
        log("%s: GNSS leak check: idle %s mA, reference %.1f mA -- ok"
            % (src.upper(), i0, ref))
        return None
    r = {"src": src, "ma": round(i0 - ref, 1), "ref_ma": round(ref, 1),
         "diag": gnss_leak_diag(modem)}
    GNSS_STATE["leaks2"] += 1
    log("%s: !! GNSS leak by the current: %.1f mA over the reference (QGPS? "
        "says off) -> QGPSEND again (D9)" % (src.upper(), i0 - ref))
    modem.gnss_off()
    i1 = idle_median(ctx, GNSS_LEAK_RECHECK_S)
    if i1 is not None and i1 - ref <= GNSS_LEAK_MA:
        r["fix"] = "qgpsend"
    else:
        log("%s: !! still %.1f mA over -> CFUN cycle" % (src.upper(),
                                                         (i1 or 0) - ref))
        modem.cfun_cycle()
        modem.wait_reg(60)
        modem.activate_pdp()
        modem.wait_rrc_idle(30)
        i1 = idle_median(ctx, GNSS_LEAK_RECHECK_S)
        r["fix"] = "cfun" if (i1 is not None and
                              i1 - ref <= GNSS_LEAK_MA) else "none"
    r["ma_after"] = round((i1 or 0) - ref, 1)
    log("%s: GNSS leak: fix %s, %.1f mA over after it"
        % (src.upper(), r["fix"], r["ma_after"]))
    GNSS_STATE["leak"] = r
    return r


def gnss_restore():
    """Last try and fix from health.json -- call once at start. Without it
    every restart would spend a GNSS try (tens of mA for up to 2 min)."""
    g = store.gnss_load()
    if g.get("try_t"):
        GNSS_STATE["try_t"] = g["try_t"]
    if g.get("fix") and g.get("t"):
        GNSS_STATE["fix"] = dict(g["fix"])
        GNSS_STATE["t"] = g["t"]
        geo = g.get("geo") or {}          # the cell of the fix
        GNSS_STATE["cell"] = geo.get("cell")
        GNSS_STATE["cells"] = dict(geo.get("cells") or {})
        GNSS_STATE["moved"] = geo.get("moved")
        GNSS_STATE["reloc_g"] = bool(geo.get("reloc_g"))


def gnss_g(ctx, slot):
    """Measure the position and send gnss_fix. Rules: once a day; no RAT
    switch (planned into a Cat-M slot); on failure the message still goes
    and QuecLocator is tried."""
    modem, meter, tx = ctx["modem"], ctx["meter"], ctx["tx"]
    log("G: position (%s/%s)" % (slot["plmn"], slot["rat"]))
    meter.reset()
    msg = base_msg(slot, "gnss_fix")
    net = label_msg(modem, slot, msg)
    rat = msg["rat"]
    combo = "%s/%s" % (msg["plmn"], rat)
    if GNSS_STATE["moved"]:
        GNSS_STATE["reloc_g"] = True      # once per move
        msg["reloc"] = GNSS_STATE["moved"]
    tried = False

    fix, fail = None, None
    if not cfg.GNSS_ENABLED:
        fail = {"why": "gnss_disabled"}
    elif GNSS_RATS and rat not in GNSS_RATS:
        log("G: no fix on %s (shared Rx chain) -> API directly" % rat)
        GNSS_STATE["try_t"] = now_epoch()
        fail = {"why": "rat_no_gnss", "rat": rat}
    else:
        tried = True
        fix, fail = gnss_fix(modem, meter, rat)

    if fix:
        msg["gnss"] = dict(fix)
        msg["gnss"]["rat_used"] = rat
        _fix_cell(net, combo)
    else:
        if fail:
            msg["gnss_fail"] = dict(fail)
            msg["gnss_fail"]["rat_used"] = rat
        if cfg.QLBS_ENABLED:
            log("G: no fix -> trying QuecLocator (cell position)")
            q = modem.qlbs(cfg.QLBS_TIMEOUT_S, cfg.QLBS_TOKEN)
            if q.get("lat") is not None:
                msg["gnss"] = q
                msg["gnss"]["rat_used"] = rat
                GNSS_STATE["fix"] = dict(q)
                GNSS_STATE["t"] = now_epoch()
                GNSS_STATE["fails"] = 0
                _fix_cell(net, combo)
            else:
                msg["qlbs_fail"] = q

    GNSS_STATE["in_window"] = False
    GNSS_STATE["e_mj"] = 0.0
    _geo_save()
    xd = GNSS_STATE.pop("xtra_dl", None)
    if xd:
        msg["xtra_dl"] = xd
    msg["pwr"] = meter.stats()
    ok, _ = tx.send(msg, "G")
    log("G: %s, cost %.0f mJ in %.0f s"
        % ("position sent" if msg.get("gnss") else "no position",
           msg["pwr"]["e_mj"], msg["pwr"]["win_s"]))
    if xd and xd.get("why") not in ("valid", "ok"):
        gnss_late_check(modem)
    GNSS_STATE["off_t"] = None
    if tried:
        # the engine ran -- is its current really gone? (60 s idle)
        try:
            gnss_leak_check(ctx, combo, "g")
        except Exception as e:
            log("G: leak check failed: %r" % (e,))
    meter.reset()                       # the leak check is not A's energy
    return {"ok": bool(msg.get("gnss")), "sent": ok}


def gnss_late_check(modem):
    """After a G whose XTRA was not valid, AT+QGPS? once more
    GNSS_LATE_CHECK_S after QGPSEND -- the module may download XTRA after
    our QGPSEND and start the engine by itself (GNSS AN 3.5.3).
    Found ON = QGPSEND (verified) and a leak counted (ops.gnss_leak)."""
    t = GNSS_STATE.get("off_t")
    if t is None:
        return None
    left = GNSS_LATE_CHECK_S - time.ticks_diff(time.ticks_ms(), t) / 1000.0
    if left > 0:
        log("G: XTRA not valid -- AT+QGPS? again in %.0f s" % left)
        _nap(left)
    if modem.gnss_state() != 1:
        return False
    o = modem.gnss_off()
    GNSS_STATE["leaks"] += 1
    log("G: !! the module started GNSS by itself after QGPSEND (XTRA "
        "autostart) -> QGPSEND (off %s), leak %d"
        % (o.get("off_ok"), GNSS_STATE["leaks"]))
    return True
