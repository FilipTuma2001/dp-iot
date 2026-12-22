# rotation.py -- the combo switch, the country rotation, what is due.
# Role: STATE (the node's RAM state) and set_doing(); the rotation of the
#   country the module is in (foreign_mcc, country_unknown, rat_absent);
#   next_combo() -> enter_combo() -> modem.enter_state(); rebase_slot()
#   after the first good A; due_modes(); run_mode() -- runs P / C / B / G
#   guarded (a crash -> mode_fail, a mode off after MODE_FAIL_LIMIT).
#   12.2: slot_close() before the last cycle's metrics are dropped (R4),
#   the first A of a new slot at MIN_WINDOW_S (R5), ph.reg (R6).
# Does not: decide the order inside a slot (plan) or measure (mode_*).
# Public: STATE, set_doing, run_mode, next_combo, country_rotation,
#   rebase_slot, due_modes, profile_needed, slot_close, fast_a.
# Called by: app; rescue, startup, ble_cmd (STATE).
import json
import time

import config as cfg
import health
import inact
import mode_a
import mode_b
import mode_c
import mode_g
import mode_p
import mode_t
import plan
import report
import store
import util
from util import log, now_epoch


# Crashes of a mode before it is switched off until restart (telemetry
# is the only proof the node is alive).
MODE_FAIL_LIMIT = 3

STATE = {"doing": "start", "slot": None, "rot": None, "wdt": None,
         "disabled": [], "crashes": {}, "rescues": 0, "at_req": [],
         "ble": None,
         # last rescue: ticks_ms and the stage already run
         "rescue_at": None, "rescue_stage": 0,
         # arm.txt content at start -> ops.armed (where did it crash?)
         "armed": None}


def set_doing(what):
    """STATE["doing"] and the mode of the breadcrumbs together."""
    STATE["doing"] = what
    util.DOING[0] = what


def rebase_slot(ctx, slot, rot):
    """Align the slot with the real network after the first cycle A (the
    slot is created before registration settles). A mismatch goes out as
    state_change why="rebase" -- a finding, not a cleanup."""
    modem, tx = ctx["modem"], ctx["tx"]
    try:
        plmn = modem.registered_plmn()
        rat = modem.current_rat() or slot.get("rat")
    except Exception as e:
        log("rebase: network state unreadable (%s)" % e)
        return slot
    if not plmn or (plmn == slot.get("plmn") and rat == slot.get("rat")):
        return slot
    log("!! REBASE: slot was %s/%s, the node is really on %s/%s -- "
        "aligning and clearing done modes"
        % (slot.get("plmn"), slot.get("rat"), plmn, rat))
    msg = report.base_msg(slot, "state_change")
    msg["plmn"] = plmn
    msg["rat"] = rat or "unknown"
    msg["want_plmn"] = slot.get("plmn") or "unknown"
    msg["want_rat"] = slot.get("rat") or "unknown"
    msg["shoda"] = False
    msg["pinned"] = bool(slot.get("pinned"))
    msg["ok"] = True                   # cycle A just passed, data go
    msg["why"] = "rebase"
    msg["t_state_s"] = 0.0
    msg["e_state_mj"] = 0.0
    msg["rat_in_table"] = bool(rat and rat in cfg.plmn_rats(plmn))
    try:
        tx.send(msg, "S")
    except Exception as e:
        log("rebase: message not sent (%s)" % e)
    slot["plmn"], slot["rat"] = plmn, rat or slot.get("rat")
    slot["done"] = []                  # those belonged to ANOTHER combo
    if rot is not None:
        plan.rotation_find(rot, plmn, slot["rat"])
    return slot


# =========================================================================
#  STATE TRANSITION
# =========================================================================
def enter_combo(ctx, plmn, rat, in_table=True, idx=0):
    """Switch to (plmn, rat) and create the slot. The whole switch is
    modem.enter_state(); here only the message, counters and the slot."""
    modem, meter, tx = ctx["modem"], ctx["meter"], ctx["tx"]
    log("=== SLOT %d: %s (%s) / %s ==="
        % (idx, plmn, cfg.plmn_name(plmn), rat))
    set_doing("switch")
    e0 = meter.e_mj
    r = modem.enter_state(plmn, rat, timeout_s=180, pin=True,
                          verify_data=True, ping_host=inact.INACT_PING_HOST,
                          arm=store.arm)
    store.disarm()
    # which network does the module SEE (registered or camped)?
    # Another MCC = we are abroad -- not a failure of the combo
    seen = r.get("plmn") or r.get("camped_plmn")
    if not r.get("match") and not seen:
        try:
            seen = modem.camped_plmn()
        except Exception:
            seen = None
    r["seen_plmn"] = seen
    slot = plan.new_slot(r.get("plmn") or plmn, r.get("rat") or rat,
                        time.ticks_ms(), cfg.INTERVAL_A_S, idx, in_table)
    # labelled by what the module REALLY reports; the intent is kept
    slot["want_plmn"], slot["want_rat"] = plmn, rat
    slot["pinned"] = bool(r.get("pinned"))
    slot["first"] = profile_needed(slot["plmn"], slot["rat"])

    msg = report.base_msg(slot, "state_change")
    msg["plmn"] = slot["plmn"] or "unknown"
    msg["rat"] = slot["rat"] or "unknown"
    msg["want_plmn"] = plmn
    msg["want_rat"] = rat
    msg["shoda"] = bool(r.get("match"))
    msg["pinned"] = slot["pinned"]
    msg["ok"] = bool(r.get("ok"))
    msg["why"] = r.get("why", "?")
    msg["t_state_s"] = r.get("t_state_s", 0.0)
    msg["e_state_mj"] = round(meter.e_mj - e0, 1)
    msg["rat_in_table"] = in_table
    for k in ("t_register_s", "steered_to"):
        if r.get(k) is not None:
            msg[k] = r[k]
    if r.get("reg_how") is not None:
        msg["reg_jak"] = r["reg_how"]
    rat_availability(msg, r, plmn, rat, in_table)
    if msg.get("why") == "foreign_mcc":
        slot["foreign_plmn"] = r.get("seen_plmn")     # -> its rotation
    tx.send(msg, "S")
    meter.reset()                      # the slot starts with a clean window
    ctx["prev"] = {}
    fast_a(slot)
    if getattr(cfg, "PHASES", True):   # R6: ph.reg of the first A
        ctx["ph_reg"] = [msg["e_state_mj"], round(msg["t_state_s"], 2)]
    if not r.get("ok"):
        slot["reg_fail"] += 1
    return slot


def fast_a(slot):
    """R5 (FIRST_A_FAST): the first A of a slot once its window has
    MIN_WINDOW_S (the meter was just reset), not a whole INTERVAL_A_S
    later; flagged ops.win_short."""
    if getattr(cfg, "FIRST_A_FAST", True):
        slot["next_a"] = time.ticks_add(time.ticks_ms(),
                                        mode_a.MIN_WINDOW_S * 1000)
        slot["fast_a"] = True


def slot_close(ctx, slot, why):
    """R4 (SLOT_CLOSE): before the TX metrics of the last cycle A are
    dropped (a rotation; a mode -- only when an A ran since the last reset):
    those metrics, its phases, health / DL, the partial window since it and
    the slot's counts, labelled with the combo of that telemetry, into the
    queue. No connection for it: every flush keeps it (tx keep_close)
    until the PUBACK of the next telemetry (mode_a). Returns True when
    queued."""
    if not getattr(cfg, "SLOT_CLOSE", True):
        return False
    prev = ctx.get("prev") or {}
    if why != "rotate" and not prev.get("tx"):
        return False
    meter, modem = ctx["meter"], ctx["modem"]
    lab = prev.get("label") or (None, None)
    m = report.base_msg(slot, "slot_close")
    m["plmn"] = lab[0] or slot.get("plmn") or "unknown"
    m["rat"] = lab[1] or slot.get("rat") or "unknown"
    m.update({"why": why, "seq_last": ctx.get("seq"),
              "a_ok": slot.get("a_ok", 0), "a_fail": slot.get("a_fail", 0),
              "slot_s": round(plan.slot_age_s(slot, time.ticks_ms()))})
    w = meter.stats()
    m["win"] = dict((k, w[k]) for k in ("win_s", "e_mj", "i_avg_ma",
                                        "i_max_ma") if k in w)
    pwr = dict(prev.get("tx") or {})
    ph = mode_a.phases(ctx, meter, prev) \
        if getattr(cfg, "PHASES", True) else None
    if ph:
        pwr["ph"] = ph
    if pwr:
        m["pwr"] = pwr
    c = {}
    if prev.get("lat_ms") is not None:
        c["lat_ms"] = prev["lat_ms"]
    rel, t_end = modem.rrc_rel_at, prev.get("t_tx_end")
    if rel is not None and t_end is not None \
            and time.ticks_diff(rel, t_end) >= 0:
        c["t_rel_s"] = round(time.ticks_diff(rel, t_end) / 1000.0, 1)
    if c:
        m["conn"] = c
    for k in ("data", "health", "dl"):
        if prev.get(k):
            m[k] = prev[k]
    store.pending_append(json.dumps(m))
    ctx["tx"].keep_close = True
    log("%s: slot_close of %s/%s queued (A ok=%d fail=%d)"
        % (why, m["plmn"], m["rat"], m["a_ok"], m["a_fail"]))
    return True


def rat_availability(msg, r, plmn, rat, in_table):
    """Did (plmn, rat) register? Reached -> counters cleared, and a
    RAT the list does not name is "rat_found". Not reached
    RAT_ABSENT_FAILS x in a row -> "rat_absent" (or "rejected" when the
    network denied it, with its cause) and skipped for 7 days. The
    original reason stays in state_why."""
    if r.get("match"):
        store.rat_ok(plmn, rat)
        if not in_table:
            msg["why"] = "rat_found"
            log("RAT FOUND: %s/%s registered although the list does not "
                "name it" % (plmn, rat))
        return
    seen = r.get("seen_plmn")
    if seen and cfg.mcc_of(seen) and cfg.mcc_of(seen) != cfg.mcc_of(plmn):
        # the module is in another country -- counting it would
        # skip the home combos for 7 days after the return
        msg["why"] = "foreign_mcc"
        msg["seen_plmn"] = seen
        log("RAT: %s/%s not reached, the module sees %s (MCC %s) -- not "
            "counted (foreign_mcc)" % (plmn, rat, seen, cfg.mcc_of(seen)))
        return
    denied = r.get("reg_stat") == "3" or r.get("reject_cause") is not None
    kind = "rejected" if denied else "rat_absent"
    n, marked = store.rat_fail(plmn, rat, kind, r.get("reject_cause"))
    msg["fails"] = n
    if r.get("reject_cause") is not None:
        msg["reject_cause"] = r["reject_cause"]
    if marked:
        msg["state_why"] = msg.get("why", "?")
        msg["why"] = kind
        log("RAT %s: %s/%s failed %dx in a row -> skipped for %d d"
            % (kind.upper(), plmn, rat, n, cfg.RAT_ABSENT_RECHECK_S // 86400))


def profile_needed(plmn, rat):
    """Is mode P due on this combo (no valid profile)?"""
    return plan.profile_due(store.probed_age_s(plmn, rat),
                           store.probed_ok(plmn, rat),
                           cfg.PROFILE_TTL_S, cfg.PROFILE_RETRY_S)


def country_rotation(ctx, plmn):
    """The rotation of the country the node is in -- the MCC of the
    serving network. A country outside PLMN_RAT gets an EMPTY rotation:
    telemetry only on the network the module chose itself (a manual lock
    is cancelled), and one state_change why=country_unknown."""
    mcc = cfg.mcc_of(plmn)
    combos = cfg.combos(mcc) if mcc else []
    rot = plan.new_rotation([(p, r, cfg.in_table(p, r)) for p, r in combos])
    rot["mcc"] = mcc
    if combos:
        log("COUNTRY: MCC %s (%s) -> %d combos: %s"
            % (mcc, cfg.plmn_country(combos[0][0]), len(combos),
               " ".join(["%s/%s" % k for k in combos])))
        return rot
    log("COUNTRY: MCC %s of %s is not in PLMN_RAT -- telemetry only, no "
        "network selection" % (mcc, plmn))
    modem = ctx["modem"]
    try:
        if modem.cops_mode() != 0:
            modem.unpin(120)
    except Exception as e:
        log("country: unpin failed (%s)" % e)
    msg = report.base_msg({"idx": 0}, "state_change")
    msg.update({"plmn": plmn or "unknown",
                "rat": modem.current_rat() or "unknown",
                "want_plmn": "unknown", "want_rat": "unknown",
                "mcc": mcc or "unknown", "shoda": False, "pinned": False,
                "ok": bool(plmn), "why": "country_unknown",
                "t_state_s": 0.0, "e_state_mj": 0.0, "rat_in_table": False})
    try:
        ctx["tx"].send(msg, "S")
    except Exception as e:
        log("country: message not sent (%s)" % e)
    return rot


def country_slot(ctx, rot):
    """A slot on the automatically chosen network (no enter_state)."""
    m = ctx["modem"]
    rot["idx"] = rot.get("idx", 0) + 1
    slot = plan.new_slot(m.registered_plmn() or "unknown",
                        m.current_rat() or "nbiot", time.ticks_ms(),
                        cfg.INTERVAL_A_S, rot["idx"], False)
    slot["country_unknown"] = True
    return slot


def next_combo(ctx, rot):
    """Advance the rotation and switch. Returns the new slot. Combos
    marked rat_absent / rejected are skipped; an empty rotation
    never selects a network."""
    if not rot["combos"]:
        return country_slot(ctx, rot)
    skip = ["%s/%s" % (k[0], k[1]) for k in rot["combos"]
            if store.rat_absent(k[0], k[1])]
    k = plan.rotation_next(rot, cfg.SLOT_FAIL_LIMIT, skip)
    if k is None:
        # "nothing to measure" must not mean "stop measuring"
        log("NOTE: every combo of MCC %s is absent -- widest setting"
            % rot.get("mcc"))
        ctx["modem"].widest(180)
        return plan.new_slot(ctx["modem"].registered_plmn() or "unknown",
                            ctx["modem"].current_rat() or "nbiot",
                            time.ticks_ms(), cfg.INTERVAL_A_S)
    rot["idx"] = rot.get("idx", 0) + 1
    return enter_combo(ctx, k[0], k[1], k[2], rot["idx"])


# =========================================================================
#  MODE DEADLINES -- what is due now
# =========================================================================
def due_modes(slot):
    """{"P","B","G"} -> due? Pure except reading caches."""
    plmn, rat = slot.get("plmn"), slot.get("rat")
    # a node that does not know where it is only gets telemetry; so does
    # a country outside the network list
    if not plmn or plmn == "unknown" or not rat \
            or slot.get("country_unknown"):
        return {"P": False, "B": False, "G": False, "C": False,
                "T": False}
    ne = now_epoch()
    p = plan.profile_due(store.probed_age_s(plmn, rat),
                        store.probed_ok(plmn, rat),
                        cfg.PROFILE_TTL_S, cfg.PROFILE_RETRY_S)
    # from health.json, survives a restart (pitfall 82)
    b = plan.snapshot_due(store.last_b("%s/%s" % (plmn, rat)), ne,
                         cfg.INTERVAL_B_S)
    # or the node moved (MCC / TAC of a combo) -- once per move
    g = (plan.gnss_due(mode_g.GNSS_STATE.get("try_t"),
                      mode_g.GNSS_STATE.get("fix"),
                      ne, cfg.GNSS_PERIOD_S)
         or mode_g.gnss_reloc_due(ne)) and cfg.GNSS_ENABLED
    if g and mode_g.GNSS_RATS and rat not in mode_g.GNSS_RATS:
        # no fix on NB-IoT: wait for a Cat-M slot if the rotation has one
        has_catm = [1 for pp, rr in cfg.combos(cfg.mcc_of(plmn))
                    if rr in mode_g.GNSS_RATS]
        if has_catm:
            g = False
    # an interrupted C again -- not in the slot it broke in
    c = plan.c_redo_due(store.c_redo().get("%s/%s" % (plmn, rat)), ne,
                       cfg.C_REDO_PERIOD_S) and "C" not in slot.get("done", [])
    return {"P": p, "B": b, "G": g, "C": c, "T": mode_t.due(slot, b)}


def c_redo_after(slot, mode, r):
    """After P (C inside) or C. An interrupted C (plmn_drift, no
    registration at all, restore failed) is marked for the NEXT slot of the
    combo (store, survives a restart) and closed for this one; a complete C
    clears the mark. A C that was itself a retry starts the 24 h period."""
    if mode not in ("P", "C") or not slot.get("plmn") \
            or slot.get("plmn") == "unknown":
        return
    key = "%s/%s" % (slot["plmn"], slot["rat"])
    why = r.get("c_interrupted") if mode == "P" else r.get("interrupted")
    if why:
        retry = mode == "C" and key in store.c_redo()
        store.c_redo_mark(key, why, retry=retry)
        if "C" not in slot["done"]:
            slot["done"].append("C")
        log("C on %s interrupted (%s) -> again in the next slot%s"
            % (key, why, " (retry: not within %d h)"
               % (cfg.C_REDO_PERIOD_S // 3600) if retry else ""))
    elif mode == "C" or r.get("c_ran"):
        if key in store.c_redo():
            log("C on %s complete -> the redo mark is cleared" % key)
        store.c_redo_clear(key)


# =========================================================================
#  RUNNING A MODE -- always wrapped
# =========================================================================
def run_mode(ctx, slot, mode):
    """Run a mode. An exception is logged and sent; the slot goes on. A
    mode crashing MODE_FAIL_LIMIT times is switched off until restart.
    The black box records the whole mode, sending included."""
    set_doing(mode)
    util.BB_MODE[0] = mode
    slot_close(ctx, slot, mode)        # R4: before the mode drops prev
    t0 = time.ticks_ms()
    try:
        if mode == "P":
            r = mode_p.profile_p(ctx, slot)
            c_redo_after(slot, "P", r)
        elif mode == "C":
            r = mode_c.ranges_c(ctx, slot)
            c_redo_after(slot, "C", r)
        elif mode == "B":
            r = mode_b.snapshot_b(ctx, slot)
            if r.get("ok"):
                store.last_b_set("%s/%s" % (slot["plmn"], slot["rat"]),
                                 now_epoch())
        elif mode == "G":
            r = mode_g.gnss_g(ctx, slot)
        elif mode == "N":
            r = health.nat_probe(ctx, slot)     # BLE "nat" only (12.2 R3)
        elif mode == "T":
            r = mode_t.psm_cycle(ctx, slot)     # 12.2 R2
        else:
            r = {"ok": False, "why": "unknown_mode"}
    except Exception as e:
        log("!! mode %s crashed: %s" % (mode, e))
        STATE["crashes"][mode] = STATE["crashes"].get(mode, 0) + 1
        try:
            ctx["tx"].send(report.fail_msg(mode, slot, e), mode)
        except Exception as e2:
            log("!! not even the crash message was sent:", e2)
        if STATE["crashes"][mode] >= MODE_FAIL_LIMIT \
                and mode not in STATE["disabled"]:
            STATE["disabled"].append(mode)
            log("!! mode %s crashed %dx in a row -> off until restart "
                "(telemetry first)" % (mode, STATE["crashes"][mode]))
        r = {"ok": False, "why": "exception"}
    else:
        if r.get("ok"):
            STATE["crashes"][mode] = 0
    finally:
        set_doing("A")
        ctx["meter"].reset()           # the mode mixed energy -> clean start
        ctx["prev"] = {}
        # after cfun_cycle() the cell is still being found (pitfall 14)
        try:
            if ctx["modem"].wait_net_ready(15) is None:
                log("%s: network not ready after the mode" % mode)
        except Exception:
            pass
    log("%s: done in %.0f s (ok=%s)"
        % (mode, time.ticks_diff(time.ticks_ms(), t0) / 1000.0, r.get("ok")))
    util.BB_MODE[0] = None
    return r
