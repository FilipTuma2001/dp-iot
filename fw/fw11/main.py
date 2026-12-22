# main.py -- FW 11: the main loop rotates MNO x RAT, modes run inside a slot.
#
#   OUTER LOOP = STATE     (PLMN, RAT) pair, switched only by enter_state()
#     INNER LOOP           P (+C) > B > G > A, each at most once per slot
#
# Upload to the Pico: config, util, store, fsm, modes, bg95, ble_log,
# sensors, boot, main (+ digicert_g2.pem, secrets.py). main.py autostarts.

import gc
import json
import time

from machine import I2C, Pin, reset

import config as cfg
import fsm
import modes
import store
from bg95 import BG95
from sensors import BME280, EnergyMeter, INA219
import util
from util import LOG_RING, TICK, log, mem_free, mem_free_gc, nap, now_epoch

FW_VER = modes.FW_VER

# Rescue limits for fsm.rescue_stage(), in this order.
RESCUE_LIMITS = (cfg.RESCUE_SILENT_1_S, cfg.RESCUE_SILENT_2_S,
                 cfg.RESCUE_SILENT_3_S, cfg.RESCUE_SILENT_4_S,
                 cfg.RESCUE_BOOTS_1, cfg.RESCUE_BOOTS_2,
                 cfg.RESCUE_BOOTS_3, cfg.RESCUE_BOOTS_4)

# Crashes of a mode before it is switched off until restart (telemetry
# is the only proof the node is alive).
MODE_FAIL_LIMIT = 3

# Estimated duration of the longest mode (config check only). 11.05a:
# + 80 s for ACT_LOW (1-2 sleeping points on a combo with PSM, 40-80 s).
# 11.05b: + the reg_timeout pauses of one cluster in C (A4).
P_DURATION_S = 2980 + modes.C_REG_PAUSE_BUDGET_S

RESET_CAUSE = [None]

STATE = {"doing": "start", "slot": None, "rot": None, "wdt": None,
         "disabled": [], "crashes": {}, "rescues": 0, "at_req": [],
         "ble": None,
         # last rescue: ticks_ms and the stage already run
         "rescue_at": None, "rescue_stage": 0,
         # arm.txt content at start -> ops.armed (where did it crash?)
         "armed": None}


T_START = [None]        # ticks_ms of start -- see silence_s()


def set_doing(what):
    """STATE["doing"] and the mode of the breadcrumbs (S3) together."""
    STATE["doing"] = what
    util.DOING[0] = what


def fmt_s(v):
    """Seconds for the log; None = "-" (F2: 'silence Nones')."""
    return "-" if v is None else "%ds" % v


def silence_s(now):
    """How long nothing went out, in s. From health.json normally; with an
    unsynced RTC (F1: no stamp) from ticks since the last good publish of
    this run; with no successful publish yet, the time SINCE START (a node
    that never sent anything must still reach the rescue). 11.05d D13: a
    start after a REPL stop counts from the start until its first publish
    (24. 10.: both starts after a long REPL ran rescue stage 1 at once)."""
    if store.REPL_BOOT[0] and store.ok_ticks() is None \
            and T_START[0] is not None:
        return max(0, time.ticks_diff(now, T_START[0]) // 1000)
    t = store.silent_s()
    if t is not None:
        return t
    ok_t = store.ok_ticks()
    if ok_t is not None:
        return max(0, time.ticks_diff(now, ok_t) // 1000)
    if T_START[0] is None:
        return 0
    return max(0, time.ticks_diff(now, T_START[0]) // 1000)


def rescue_needed(now):
    """Rescue now, and which stage? 0 = no. COOLDOWN between attempts and
    ESCALATION: each further attempt goes one stage up."""
    stage = fsm.rescue_stage(silence_s(now), store.boots_since_ok(),
                             RESCUE_LIMITS)
    if stage <= 0:
        return 0
    last = STATE["rescue_at"]
    if last is not None and \
            time.ticks_diff(now, last) < cfg.RESCUE_COOLDOWN_S * 1000:
        return 0
    return max(stage, min(4, STATE["rescue_stage"] + 1))


def restart(why, wait_s=3, ctx=None):
    """The ONLY way the firmware restarts itself (R3). The reason goes to
    flash first (reset_cause is 3 for machine.reset() AND the watchdog on
    RP2350, pitfall 99); unreported revive results go to pending."""
    log("RESTART (%s)" % why)
    store.reset_why_set(why)
    if ctx is not None:
        try:
            for m in modes.revive_msgs(ctx, STATE.get("slot") or {}):
                store.pending_append(json.dumps(m))
        except Exception as e:
            log("restart: revive messages not stored:", e)
    nap(wait_s)
    reset()


# =========================================================================
#  RESCUE -- ladder from the cheapest to the widest
# =========================================================================
def rescue(modem, tx, stage, why, ctx=None):
    """The rescue ladder (_rescue); its crumbs carry the mode "rescue"."""
    util.DOING[0] = "rescue"
    try:
        return _rescue(modem, tx, stage, why, ctx)
    finally:
        util.DOING[0] = STATE["doing"]


def _rescue(modem, tx, stage, why, ctx=None):
    """Rescue ladder up to `stage`. Returns True on success. Every stage is
    verified BY A PUBLISH, not by a registration. It starts by REVIVING a
    deaf module (C3): stages 1-3 are only AT commands, and on 24. 9. they
    talked to a deaf module for 3 hours."""
    log("=== RESCUE (%s), stage %d ===" % (why, stage))
    STATE["rescues"] += 1
    STATE["rescue_at"] = time.ticks_ms()
    STATE["rescue_stage"] = stage
    store.health_stage_set(stage)
    # flash flag: a crash during rescue must start with AT+COPS=0 next time
    store.arm("rescue:%d" % stage)

    def verify(step):
        """Did data pass? The rescue message is the data-path test."""
        msg = modes.base_msg({"plmn": None, "rat": None, "idx": 0}, "rescue")
        msg["stage"] = step
        msg["why"] = why
        msg["plmn"] = modem.registered_plmn() or "unknown"
        msg["rat"] = modem.current_rat() or "unknown"
        msg["boots_since_ok"] = store.boots_since_ok()
        msg["silent_s"] = store.silent_s()
        msg["silent_est"] = store.silent_est()
        msg["bb_tail"] = store.bb_tail(700)
        if STATE.get("armed"):
            msg["ops"]["armed"] = str(STATE["armed"])[:40]
        # probe=True: a test, not a measurement -- not stored on failure
        ok, _ = tx.send(msg, "R", probe=True)
        if ok:
            log("RESCUE: stage %d worked -- data passes (%s)"
                % (step, msg["plmn"]))
        return ok

    # --- C3: is the module alive at all? ---------------------------------
    rv = modem.revive("rescue")
    if rv.get("level") != 0:
        store.deaf_mark()
    if rv.get("stop") == "rate_limited":
        # S7: a restart would only bypass the pulse budget
        log("RESCUE: pulse budget exhausted -- no restart, waiting (S7)")
        store.disarm()
        return False
    if rv.get("level") == -1:
        # AT into a dead module makes no sense: skip stages 1-3 (R5 path)
        log("RESCUE: module still deaf after revive -> restart, plmn_good "
            "kept")
        store.disarm()
        restart("revive_failed", ctx=ctx)
        return False

    # --- 0) cheapest: armed PSM or eDRX ----------------------------------
    modem.psm_disable()
    modem.edrx_disable()
    modem.cfun_cycle()
    if modem.wait_reg(120) is not None:
        modem.activate_pdp()
        if verify(0):
            store.disarm()
            return True
    if stage < 1:
        store.disarm()
        return False

    # --- 1) cancel a manual network lock (persistent) --------------------
    modem.unpin(120)
    if modem.wait_reg(120) is not None:
        modem.activate_pdp()
        if verify(1):
            store.disarm()
            return True
    if stage < 2:
        store.disarm()
        return False

    # --- 2) both technologies ---------------------------------------------
    if modem.widest(180) and verify(2):
        store.disarm()
        return True
    if stage < 3:
        store.disarm()
        return False

    # --- 3) back to the last network where data provably went ------------
    good = store.plmn_good()
    if good:
        log("RESCUE: trying the last working network %s (%s)"
            % (good, cfg.plmn_name(good)))
        r = modem.select_plmn(good, timeout_s=180, verify_data=True,
                              ping_host=modes.INACT_PING_HOST)
        if r.get("ok") and verify(3):
            store.disarm()
            return True
        modem.unpin(120)
    if stage < 4:
        store.disarm()
        return False

    # --- 4) forget everything and restart ----------------------------------
    if store.deaf():
        # R5: the NETWORK was fine, the module was deaf -- keep plmn_good
        log("RESCUE: stage 4 after a deaf module -> restart, plmn_good kept")
        store.disarm()
        restart("revive_failed", ctx=ctx)
        return False
    # restart only when there was something to forget (otherwise a long
    # coverage outage would just reboot in a loop)
    had_proof = bool(store.plmn_good())
    log("RESCUE: forgetting the last working network%s"
        % (" and restarting" if had_proof else " (already empty -> no "
           "restart, widest setting only)"))
    store.plmn_good_forget()
    modem.unpin(120)
    store.disarm()
    if had_proof:
        # R12: the module answers but data do not pass -- reboot the MODULE
        # too (a Pico reset never touches it): AT+CFUN=1,1, else RESET_N
        modem.module_reboot(120)
        restart("rescue4", ctx=ctx)
    else:
        modem.widest(180)
    return False


# =========================================================================
#  WATCHDOG -- armed WDT_BOOT_GRACE_S after start (R10)
# =========================================================================
def reset_cause():
    """Why the node restarted last. Returns (number, name)."""
    try:
        import machine
        c = machine.reset_cause()
    except Exception:
        return None, "unknown"
    names = {}
    for name in ("PWRON_RESET", "HARD_RESET", "WDT_RESET",
                 "DEEPSLEEP_RESET", "SOFT_RESET"):
        try:
            names[getattr(machine, name)] = name
        except AttributeError:
            pass
    return c, names.get(c, "?")


def arm_wdt(why="after the first successful cycle A"):
    """Arm the watchdog once (it cannot be disabled on the RP2350)."""
    if not cfg.WDT_ENABLED or STATE["wdt"] is not None \
            or STATE.get("wdt_off"):
        return
    try:
        from machine import WDT
        STATE["wdt"] = WDT(timeout=cfg.WDT_TIMEOUT_MS)
        log("Watchdog armed (%d ms) -- %s" % (cfg.WDT_TIMEOUT_MS, why))
    except Exception as e:
        STATE["wdt_off"] = True
        log("Watchdog unavailable (%s) -- continuing without it" % e)


def wdt_tick():
    """Feed the watchdog; arm it WDT_BOOT_GRACE_S after start (R10). Until
    11.03 it waited for the first successful cycle A, so after a restart
    P, C or a rescue ran unguarded (26. 9.: 16 h of silence). The grace is
    the Thonny window for Ctrl+C after power-on."""
    w = STATE["wdt"]
    if w is None and T_START[0] is not None and time.ticks_diff(
            time.ticks_ms(), T_START[0]) >= cfg.WDT_BOOT_GRACE_S * 1000:
        arm_wdt("%d s after start" % cfg.WDT_BOOT_GRACE_S)
        w = STATE["wdt"]
    if w is not None:
        w.feed()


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
    msg = modes.base_msg(slot, "state_change")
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
        fsm.rotation_find(rot, plmn, slot["rat"])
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
                          verify_data=True, ping_host=modes.INACT_PING_HOST,
                          arm=store.arm)
    store.disarm()
    # 11.05d D4: which network does the module SEE (registered or camped)?
    # Another MCC = we are abroad -- not a failure of the combo
    seen = r.get("plmn") or r.get("camped_plmn")
    if not r.get("match") and not seen:
        try:
            seen = modem.camped_plmn()
        except Exception:
            seen = None
    r["seen_plmn"] = seen
    slot = fsm.new_slot(r.get("plmn") or plmn, r.get("rat") or rat,
                        time.ticks_ms(), cfg.INTERVAL_A_S, idx, in_table)
    # labelled by what the module REALLY reports; the intent is kept
    slot["want_plmn"], slot["want_rat"] = plmn, rat
    slot["pinned"] = bool(r.get("pinned"))
    slot["first"] = profile_needed(slot["plmn"], slot["rat"])   # B5

    msg = modes.base_msg(slot, "state_change")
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
    if not r.get("ok"):
        slot["reg_fail"] += 1
    return slot


def rat_availability(msg, r, plmn, rat, in_table):
    """B4: did (plmn, rat) register? Reached -> counters cleared, and a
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
        # 11.05d D4: the module is in another country -- counting it would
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
    return fsm.profile_due(store.probed_age_s(plmn, rat),
                           store.probed_ok(plmn, rat),
                           cfg.PROFILE_TTL_S, cfg.PROFILE_RETRY_S)


def country_rotation(ctx, plmn):
    """B4: the rotation of the country the node is in -- the MCC of the
    serving network. A country outside PLMN_RAT gets an EMPTY rotation:
    telemetry only on the network the module chose itself (a manual lock
    is cancelled), and one state_change why=country_unknown."""
    mcc = cfg.mcc_of(plmn)
    combos = cfg.combos(mcc) if mcc else []
    rot = fsm.new_rotation([(p, r, cfg.in_table(p, r)) for p, r in combos])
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
    msg = modes.base_msg({"idx": 0}, "state_change")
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
    slot = fsm.new_slot(m.registered_plmn() or "unknown",
                        m.current_rat() or "nbiot", time.ticks_ms(),
                        cfg.INTERVAL_A_S, rot["idx"], False)
    slot["country_unknown"] = True
    return slot


def next_combo(ctx, rot):
    """Advance the rotation and switch. Returns the new slot. Combos
    marked rat_absent / rejected are skipped (B4); an empty rotation
    never selects a network."""
    if not rot["combos"]:
        return country_slot(ctx, rot)
    skip = ["%s/%s" % (k[0], k[1]) for k in rot["combos"]
            if store.rat_absent(k[0], k[1])]
    k = fsm.rotation_next(rot, cfg.SLOT_FAIL_LIMIT, skip)
    if k is None:
        # "nothing to measure" must not mean "stop measuring"
        log("NOTE: every combo of MCC %s is absent -- widest setting"
            % rot.get("mcc"))
        ctx["modem"].widest(180)
        return fsm.new_slot(ctx["modem"].registered_plmn() or "unknown",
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
    # a country outside the network list (B4)
    if not plmn or plmn == "unknown" or not rat \
            or slot.get("country_unknown"):
        return {"P": False, "B": False, "G": False, "C": False}
    ne = now_epoch()
    p = fsm.profile_due(store.probed_age_s(plmn, rat),
                        store.probed_ok(plmn, rat),
                        cfg.PROFILE_TTL_S, cfg.PROFILE_RETRY_S)
    # R6: from health.json, survives a restart (pitfall 82)
    b = fsm.snapshot_due(store.last_b("%s/%s" % (plmn, rat)), ne,
                         cfg.INTERVAL_B_S)
    # 11.05d D1: or the node moved (MCC / TAC of a combo) -- once per move
    g = (fsm.gnss_due(modes.GNSS_STATE.get("try_t"),
                      modes.GNSS_STATE.get("fix"),
                      ne, cfg.GNSS_PERIOD_S)
         or modes.gnss_reloc_due(ne)) and cfg.GNSS_ENABLED
    if g and modes.GNSS_RATS and rat not in modes.GNSS_RATS:
        # no fix on NB-IoT: wait for a Cat-M slot if the rotation has one
        has_catm = [1 for pp, rr in cfg.combos(cfg.mcc_of(plmn))
                    if rr in modes.GNSS_RATS]
        if has_catm:
            g = False
    # F4 (11.05): an interrupted C again -- not in the slot it broke in
    c = fsm.c_redo_due(store.c_redo().get("%s/%s" % (plmn, rat)), ne,
                       cfg.C_REDO_PERIOD_S) and "C" not in slot.get("done", [])
    return {"P": p, "B": b, "G": g, "C": c}


def c_redo_after(slot, mode, r):
    """F4: after P (C inside) or C. An interrupted C (plmn_drift, no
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
    The black box records the whole mode, sending included (R13)."""
    set_doing(mode)
    util.BB_MODE[0] = mode
    t0 = time.ticks_ms()
    try:
        if mode == "P":
            r = modes.profile_p(ctx, slot)
            c_redo_after(slot, "P", r)
        elif mode == "C":
            r = modes.ranges_c(ctx, slot)
            c_redo_after(slot, "C", r)
        elif mode == "B":
            r = modes.snapshot_b(ctx, slot)
            if r.get("ok"):
                store.last_b_set("%s/%s" % (slot["plmn"], slot["rat"]),
                                 now_epoch())
        elif mode == "G":
            r = modes.gnss_g(ctx, slot)
        else:
            r = {"ok": False, "why": "unknown_mode"}
    except Exception as e:
        log("!! mode %s crashed: %s" % (mode, e))
        STATE["crashes"][mode] = STATE["crashes"].get(mode, 0) + 1
        try:
            ctx["tx"].send(modes.fail_msg(mode, slot, e), mode)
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


# =========================================================================
#  BLE -- commands (list in docs/BLE_prikazy.md)
# =========================================================================
# READ FREELY, WRITE ONLY FROM THE WHITELIST (all three are recoveries).
# A typo on a phone must not kill a node abroad (pitfall 59).
AT_WRITE_WHITELIST = ("AT+COPS=0", "AT+CPSMS=0", "AT+CEDRXS=0")
AT_DIAG = ("AT+COPS?", "AT+CEREG?", "AT+QIACT?", "AT+QNWINFO", "AT+QCSQ")


def at_allowed(cmd):
    """May this AT command run from BLE? Returns (True/False, reason)."""
    c = (cmd or "").strip()
    if not c.upper().startswith("AT"):
        return False, "not an AT command"
    if len(c) > 60:
        return False, "too long"
    up = c.upper()
    if up in [w.upper() for w in AT_WRITE_WHITELIST]:
        return True, "whitelist"
    if "=" in c:
        return False, "write not on whitelist"
    return True, "query"


HELP = ("h=help s=status w=where n=networks d=diagnostics "
        "p=profile c=ranges b=snapshot g=position f=forget profile "
        "t=rotate now r=COPS=0 x=rescue o=revive k=black box m=memory "
        "l=log q=BLE off site [name]=place label AT+...? = query")


def ble_site(raw):
    """11.05d D2: "site" = the label, "site <name>" = a new one (a-z 0-9 -,
    max 24) -> health.json and a state_change why=site."""
    parts = raw.split(None, 1)
    if len(parts) == 1:
        return "site=%s" % store.site()
    name = parts[1].strip().lower()
    old = store.site_set(name)
    if old is None:
        return "REFUSED: site is a-z, 0-9, '-', 1-%d characters" % (
            store.SITE_MAX)
    STATE["site_msg"] = (old, name)
    log("SITE: %s -> %s" % (old, name))
    return "OK: site %s -> %s (state_change after the current action)" % (
        old, name)


def fz_txt(ctx):
    """11.05e kap. 3: frozen modules / shadowed by the FS ("0/0" = .mpy)."""
    fz = ctx.get("fz")
    if not fz:
        return "0/0"
    return "%d/%d" % (fz["n"], len(fz.get("shadow") or ()))


def ble_command(cmd, ctx, slot):
    """Phone command -> reply (string). NO command waits for the modem:
    AT work is scheduled between modes."""
    c = (cmd or "").strip().lower()
    s = slot or {}
    if c in ("h", "?", "help"):
        return HELP
    if c == "site" or c.startswith("site "):
        return ble_site((cmd or "").strip())
    if c in ("s", "status"):
        g = modes.gates()
        return ("fw=%s up=%ds seq=%s pending=%d a_ok=%d a_fail=%d "
                "boot=%s boots_since_ok=%d silence=%s rescues=%d "
                "revives=%d pwrkey_wake=%s gates=%s/%s(%s) off=%s mem=%d "
                "gc=%d blk=%d site=%s sas=%s rdy=%s fz=%s"
                % (FW_VER, time.ticks_ms() // 1000, ctx.get("seq"),
                   store.pending_count(), s.get("a_ok", 0), s.get("a_fail", 0),
                   ctx.get("boots"), store.boots_since_ok(),
                   fmt_s(store.silent_s()),
                   STATE["rescues"], ctx.get("revives", 0),
                   store.pwrkey_wake_ok(), g["level"],
                   "open" if g["tau320"] else "closed", g.get("why", "-"),
                   ",".join(STATE["disabled"]) or "-", mem_free(),
                   mem_free_gc(), util.mem_max_blk(), store.site(),
                   modes.sas_days(),
                   getattr(ctx.get("modem"), "mdm_rdy_n", "-"), fz_txt(ctx)))
    if c in ("w", "where"):
        left = max(0, cfg.SLOT_S - int(fsm.slot_age_s(s, time.ticks_ms())))
        return ("slot %s: %s (%s) / %s | running=%s | lock=%s | wanted=%s/%s | "
                "done=%s | rotation in %d s"
                % (s.get("idx"), s.get("plmn"), cfg.plmn_name(s.get("plmn")),
                   s.get("rat"), STATE["doing"], s.get("pinned"),
                   s.get("want_plmn"), s.get("want_rat"),
                   ",".join(s.get("done", [])) or "-", left))
    if c in ("n", "networks", "probed"):
        v = store.probed()
        if not v:
            return "profiled: none"
        return "profiled: " + " ".join(
            ["%s(%s,%sh)" % (k, "ok" if e.get("ok") else "fail",
                             (now_epoch() - e.get("t", 0)) // 3600)
             for k, e in v.items()])
    if c in ("d", "diag"):
        STATE["at_req"] = list(AT_DIAG)
        return ("now: %s %s/%s pending=%d | %d AT queries run %s"
                % (STATE["doing"], s.get("plmn"), s.get("rat"),
                   store.pending_count(), len(AT_DIAG),
                   "now" if STATE["doing"] in ("A", "idle")
                   else "after mode " + str(STATE["doing"])))
    if c in ("p", "profile"):
        fsm.request_mode(s, "P")
        return "OK: mode P runs after the current action"
    if c in ("c", "ranges", "range"):
        fsm.request_mode(s, "C")
        return "OK: mode C (ranges) scheduled -- takes 8-20 min"
    if c in ("b", "snapshot"):
        fsm.request_mode(s, "B")
        return "OK: mode B scheduled"
    if c in ("g", "gnss", "position"):
        fsm.request_mode(s, "G")
        g = modes.gnss_block()
        if not g:
            return "OK: position scheduled (no position yet)"
        src = (modes.GNSS_STATE.get("fix") or {}).get("src", "?")
        return "%.5f, %.5f (%s, age %ss) + new measurement scheduled" % (
            g["lat"], g["lon"], src, g.get("age_s", "?"))
    if c in ("f", "forget"):
        store.probed_forget(s.get("plmn"), s.get("rat"))
        fsm.request_mode(s, "P")
        return "OK: profile %s/%s forgotten, mode P scheduled" % (
            s.get("plmn"), s.get("rat"))
    if c in ("t", "rotate", "next"):
        s["t0"] = time.ticks_add(time.ticks_ms(), -cfg.SLOT_S * 1000)
        return "OK: rotation to the next combo after the current action"
    if c in ("x", "rescue"):
        STATE["req_rescue"] = 1
        return "OK: rescue (stage 1) after the current action"
    if c in ("o", "revive"):
        # C5: runs between modes (a revive may take ~60 s)
        STATE["revive_req"] = 1
        return "OK: revive after the current action (result in the log)"
    if c in ("k", "blackbox"):
        t = store.bb_tail(1500)
        return "black box: " + (t or "(empty)")
    if c in ("r", "reset", "auto"):
        STATE["at_req"] = ["AT+COPS=0"]
        return "OK: AT+COPS=0 (back to automatic operator selection)"
    if c in ("m", "mem", "memory"):
        before = mem_free()
        gc.collect()
        return "memory: %d -> %d B free" % (before, mem_free())
    if c in ("l", "log"):
        r = LOG_RING[0]
        if r is None:
            return "log not available"
        r_sent = getattr(STATE["ble"], "_sent", 0)
        STATE["ble"]._sent = r.first
        return "OK: resending %d log lines" % (r_sent - r.first)
    if c in ("q", "quiet"):
        if STATE["ble"] is not None:
            STATE["ble"].stop()
        return "OK: advertising off (the button opens it again)"
    if (cmd or "").strip().upper().startswith("AT"):
        raw = (cmd or "").strip()
        ok, why = at_allowed(raw)
        if not ok:
            return "REFUSED (%s): allowed writes are %s" % (
                why, ", ".join(AT_WRITE_WHITELIST))
        STATE["at_req"] = [raw]
        return "OK: %s (%s) -- answer will be in the log" % (raw, why)
    return "unknown command %r (h = help)" % c[:16]


def button_event(btn, st, now, long_ms=None):
    """Non-blocking press detection. Returns "short" / "long" / None."""
    if btn is None:
        return None
    if long_ms is None:
        long_ms = cfg.BUTTON_LONG_MS
    down = btn.value() == 0
    was = st.get("down", False)
    st["down"] = down
    if down and not was:
        st["t0"] = now
        return None
    if was and not down:
        held = time.ticks_diff(now, st.get("t0", now))
        if held < 50:
            return None                        # bounce
        return "long" if held >= long_ms else "short"
    return None


def ble_setup():
    """Start BLE when enabled. Returns BleLog or None; any failure means
    "no phone log", never a crashed node."""
    if not cfg.BLE_ENABLED:
        return None
    try:
        from ble_log import BleLog, LogRing
    except Exception as e:
        log("BLE: module unavailable (%s) -- continuing without it" % e)
        return None
    try:
        LOG_RING[0] = LogRing(cfg.BLE_LOG_LINES)
        ble = BleLog(LOG_RING[0], cfg.BLE_NAME, log)
    except Exception as e:
        log("BLE: start failed (%s) -- continuing without it" % e)
        LOG_RING[0] = None
        return None
    gc.collect()
    log("BLE on (%s), free memory %d B" % (cfg.BLE_NAME, mem_free()))
    if cfg.BLE_ADV_ON_BOOT:
        ble.start(cfg.BLE_WINDOW_S)
    return ble


def service_ble(ctx, slot, btn, btn_st):
    """Button and BLE. Called from the main loop and from tick(): one
    command per pass, no waiting."""
    ble = STATE["ble"]
    ev = button_event(btn, btn_st, time.ticks_ms())
    if ev == "long":
        # 11.05d D7: >= BUTTON_LONG_MS (5 s) -- P takes up to 17 min and
        # changes the network state; said in the log AND over BLE
        log("Button: long press (>= %d ms) -> mode P" % cfg.BUTTON_LONG_MS)
        fsm.request_mode(slot, "P")
        if ble is not None:
            ble.send("button: long press -> mode P scheduled")
    elif ev == "short" and ble is not None:
        ble.start(cfg.BLE_WINDOW_S)
    if ble is None:
        return
    ble.poll()
    cmd = ble.take_cmd()
    if cmd is not None:
        try:
            reply = ble_command(cmd, ctx, slot)
        except Exception as e:
            reply = "command error: %s" % e
        log("BLE %r -> %s" % (cmd, reply))
        ble.send(reply)


def service_urc(ctx):
    """11.05b A6: READ the UART between the modes (never write): every read
    books the URCs (bg95._rx_seen), so the RRC release after the TX of
    cycle A gets its real time -- conn.t_rel_s of the next telemetry."""
    try:
        ctx["modem"].urc_lines()
    except Exception:
        pass


def service_at(ctx):
    """AT queries from BLE, one per pass and only when the modem is free."""
    ble = STATE["ble"]
    if not STATE["at_req"] or STATE["doing"] not in ("A", "idle"):
        return
    one = STATE["at_req"].pop(0)
    ok_at, _why = at_allowed(one)
    if ok_at:
        r = ctx["modem"].at(one, wait=1.0, expect=None)
        line = "%s -> %s" % (one, (r or "<no answer>").strip().replace(
            chr(13) + chr(10), " | ")[:120])
    else:
        line = "%s -> REFUSED" % one
    log("BLE AT:", line)
    if ble is not None:
        ble.send(line)


def report_revives(ctx, slot):
    """Send "revive" messages for revives that happened (pending on
    failure). Any revive other than level 0 marks the module DEAF for the
    current rescue series (R5)."""
    for m in modes.revive_msgs(ctx, slot):
        if m.get("level") != 0:
            STATE["deaf"] = True
        try:
            ctx["tx"].send(m, "V")
        except Exception as e:
            log("revive: message not sent (%s)" % e)


def service_site(ctx, slot):
    """D2: the state_change of a new site label (BLE "site <name>")."""
    sm = STATE.pop("site_msg", None)
    if not sm:
        return
    m = modes.base_msg(slot, "state_change")
    m.update({"why": "site", "site_from": sm[0],
              "plmn": slot.get("plmn") or "unknown",
              "rat": slot.get("rat") or "unknown"})
    try:
        ctx["tx"].send(m, "S")
    except Exception as e:
        log("site: message not sent (%s)" % e)


def service_revive(ctx, slot):
    """BLE "o": one revive between modes, reply with the result."""
    if not STATE.pop("revive_req", 0):
        return
    r = ctx["modem"].revive("ble")
    line = "revive: ok=%s level=%s rdy=%s cops=%s" % (
        r.get("ok"), r.get("level"), r.get("saw_rdy"), r.get("cops_kind"))
    log(line)
    if STATE["ble"] is not None:
        STATE["ble"].send(line)


# =========================================================================
#  START
# =========================================================================
def modem_silent(armed):
    """The module does not answer AT. Wait by the backoff and restart.
    NEVER RETURNS. One mode_fail message instead of a thousand silent
    restarts (pitfall 70)."""
    backoff = store.silent_backoff_s(cfg.MODEM_SILENT_BACKOFF_S)
    st = store.silent_mark(backoff)
    t_silent = store.silent_s()
    log("Modem does not answer (%d. silent start) -- reset in %d s"
        % (st.get("n", 1), backoff))
    if not st.get("reported") and backoff >= cfg.MODEM_SILENT_REPORT_S:
        try:
            msg = modes.fail_msg("init", {"plmn": None, "rat": None,
                                          "idx": 0},
                                 "modem_silent",
                                 {"boots": st.get("n"),
                                  "t_silent_s": t_silent,
                                  "silent_est": store.silent_est(),
                                  "backoff_s": backoff})
            if armed:
                msg["ops"]["armed"] = str(armed)[:40]
            store.pending_append(json.dumps(msg))
            store.silent_reported()
            log("Silence stored to pending as mode_fail/modem_silent")
        except Exception as e:
            log("modem_silent: message not stored:", e)
    restart("silent_backoff", wait_s=backoff)


def start_modem(modem, ctx, armed, first=True):
    """R11: bring the module up at start, or go to the silent backoff.
    bg95.boot_up(): Esc -> AT -> 550 ms PWRKEY -> AT -> RESET_N 2.5 s ->
    RDY -> AT. Both findings go to the first telemetry (boot_ops).
    S7: the pulses follow the budget (first = power-on start); a refused
    pulse means WAITING here with BLE running, never a restart."""
    while True:
        st = modem.boot_up(first)
        if st.get("stop") != "rate_limited":
            break
        wait = max(30, modem.pulse_wait_s())
        log("Start: module silent, pulse budget exhausted -- next try in "
            "%d s, no restart (S7)" % wait)
        ctx["boot_ops"]["revive_stop"] = "rate_limited"
        nap(wait)
    ctx["boot_ops"]["esc_ok"] = bool(st.get("esc_ok"))
    ctx["boot_ops"]["boot_reset_n"] = bool(st.get("reset_n"))
    if not st.get("ok"):
        modem_silent(armed)            # backoff nap and reset inside
    return st


def resume_lock(modem, plmn, rat):
    """S4: a slot without a switch must be LOCKED like after
    enter_state() (29. 9.: after a watchdog reset COPS=0 let mode C
    measure Vodafone on a "TMCZ Cat-M" slot). True = COPS? reads mode 1
    on plmn."""
    try:
        r = modem.lock_to(plmn, rat, 120)
    except Exception as e:
        log("resume: lock failed (%s)" % e)
        return False
    if r in ("ok", "locked"):
        log("Resume: locked on %s/%s (%s)" % (plmn, rat, r))
        return True
    log("Resume: lock on %s/%s -> %s -- full switch instead" % (plmn, rat, r))
    return False


def crash_msg(c, why):
    """S3: the previous run ended by the WATCHDOG -- its last step."""
    m = modes.base_msg({"idx": 0}, "crash")
    m.update({"step": c.get("step"), "step_code": c.get("step_code"),
              "mode": c.get("mode"), "detail": c.get("detail"),
              "up_s": c.get("up_s"), "reset_why": why,
              "bb_tail": store.bb_tail(700)})
    m["plmn"], m["rat"] = "unknown", "unknown"
    return m


def reset_reason(file_why, rc):
    """Why this boot happened. The file wins (a deliberate restart); else
    from reset_cause: power-on or -- since machine.reset() always writes
    the file -- the watchdog."""
    if file_why:
        return file_why
    try:
        import machine
        if rc == getattr(machine, "PWRON_RESET", 1):
            return "power"
        if rc == getattr(machine, "WDT_RESET", 3):
            return "wdt"
    except Exception:
        pass
    return "cause_%s" % rc


def start_checks(boots, h):
    """What must be checked before measuring starts."""
    rc, rc_name = reset_cause()
    RESET_CAUSE[0] = rc
    log("FW %s start, boot #%d, reset_cause=%s (%s)"
        % (FW_VER, boots, rc, rc_name))
    log("Networks listed: %d, home country combos: %s"
        % (len(cfg.PLMN_RAT), cfg.combos()))
    for v in fsm.check_config(cfg.SLOT_S, cfg.INTERVAL_A_S,
                              cfg.INTERVAL_B_S, P_DURATION_S,
                              len(cfg.combos()),
                              modes.act_requests(), modes.ACT_FLOOR_S,
                              modes.tau_requests(), modes.TAU_MAX_CEIL_S,
                              modes.tau_max_safe()):
        log("NOTE: %s" % v)
    store.migrate_1105c()             # 11.05c A1b: the skip of 14. 10.
    log("Mode C gates: %s, ACT_LOW %s"
        % (modes.gates(), modes.gate_act_low()))
    log("Health: silence %s boots_since_ok=%d last stage=%s"
        % (fmt_s(store.silent_s()), h.get("boots_since_ok"), h.get("stage")))


def run():
    """The node. 11.05c A4: Ctrl+C (KeyboardInterrupt itself, not a
    simulated reset) = a human at the REPL -- the next boot is not counted
    as a failed one."""
    try:
        _run()
    except KeyboardInterrupt as e:
        if type(e) is KeyboardInterrupt:
            try:
                store.repl_stop_mark()
            except Exception:
                pass
        raise


def _run():
    T_START[0] = time.ticks_ms()
    # S3: the previous run's last step, BEFORE anything writes a new one
    crumb0 = util.crumb_take()
    set_doing("start")
    boots = store.boot_count()
    h = store.health_boot()
    store.pending_recover()
    start_checks(boots, h)
    # 11.05e kap. 3: the frozen build and what the FS shadows (ops.shadow)
    fz = util.frozen_info()
    if fz:
        log("FROZEN build %s (MicroPython %s): %d modules"
            % (fz.get("utc"), fz.get("mp"), fz["n"]))
        for m in fz["shadow"]:
            log("!! FS shadows frozen %s (%s.py / %s.mpy in the FS root)"
                % (m, m, m))

    i2c = I2C(0, sda=Pin(4), scl=Pin(5), freq=100_000)
    bme = BME280(i2c)
    meter = EnergyMeter(INA219(i2c))
    STATE["ble"] = ble_setup()
    btn = None
    if cfg.BUTTON_PIN is not None:
        # 11.05d D7: GP20 on the breadboard -- a missing pin never stops
        # the node
        try:
            btn = Pin(cfg.BUTTON_PIN, Pin.IN, Pin.PULL_UP)
        except Exception as e:
            log("Button: GP%s not available (%s)" % (cfg.BUTTON_PIN, e))
    btn_st = {}

    ctx = {"modem": None, "meter": meter, "bme": bme, "tx": None, "fz": fz,
           "boots": boots, "seq": store.seq_load(), "prev": {}, "rescue": 0,
           "a_fail_row": 0, "armed": None,
           "reset_cause": RESET_CAUSE[0] if RESET_CAUSE[0] is not None
           else -1}
    slot_ref = [None]

    def _tick():
        """One service pass: watchdog FIRST (it must not depend on the
        current sample, which may raise), then current sample, then BLE."""
        wdt_tick()
        try:
            meter.sample()
        except Exception:
            pass
        if STATE["ble"] is not None:
            try:
                service_ble(ctx, slot_ref[0] or {}, btn, btn_st)
            except Exception:
                pass
    TICK[0] = _tick
    util.BB_HOOK[0] = store.bb_write   # R2: log lines to flash while armed

    modem = BG95(log=log, tick=_tick, sample=meter.sample)
    ctx["modem"] = modem
    # S7: the pulse budget survives a restart (health.json)
    modem.pulses_load(store.pulses_load(), now_epoch())
    modem.pulse_save = lambda m: store.pulses_save(
        m.pulses_epochs(now_epoch()))
    tx = modes.Sender(modem)
    tx.ctx = ctx                       # boots / seq for the batch id (S2)
    ctx["tx"] = tx

    armed = store.was_armed()          # read BEFORE init(): also for modem_silent
    # R3: why this boot happened -- only in the FIRST telemetry
    why = reset_reason(store.reset_why_pop(), RESET_CAUSE[0])
    log("Reset reason: %s (reset_cause=%s)" % (why, RESET_CAUSE[0]))
    ctx["boot_ops"] = {"reset_why": why,
                       "reset_cause": RESET_CAUSE[0]
                       if RESET_CAUSE[0] is not None else -1}
    if armed:
        ctx["boot_ops"]["armed"] = str(armed)[:40]
        ctx["boot_ops"]["bb_tail"] = store.bb_tail(700)

    # 26. 9.: 35 silent starts never tried more than 550 ms; a module hung
    # in '>' needs Esc, a stuck baseband RESET_N (R11, formalised from the
    # manual fix of 26. 9.). One RESET_N per boot; boots are >= 60 s apart.
    try:
        import machine
        first = RESET_CAUSE[0] == getattr(machine, "PWRON_RESET", 1)
    except Exception:
        first = True
    start_modem(modem, ctx, armed, first)

    store.silent_clear()               # the module answered -> backoff reset
    # the pulse provably worked (the module then answered AT)
    if getattr(modem, "pwrkey_woke", False):
        store.pwrkey_wake_mark()
    STATE["armed"] = armed
    ctx["armed"] = str(armed)[:40] if armed else None
    # Rel-12 PSM version in NVM, written only when different (takes effect
    # after the next module restart, PSM AN 3.2.3)
    try:
        modem.psm_cfg_ensure()
    except Exception as e:
        log("QPSMCFG: %s -- continuing" % e)

    # --- safety cleanup after the previous run ---------------------------
    # The flag means the previous run ended inside a dangerous operation:
    # armed PSM or a manual operator lock (both persistent).
    if armed:
        log("NOTE: previous run ended inside %r -> cancelling PSM, eDRX and "
            "manual lock, forcing a CFUN cycle" % armed)
        modem.psm_disable()
        modem.edrx_disable()
        modem.unpin(120)
        modem.cfun_cycle()
        modem.wait_reg(120)
        modem.activate_pdp(force=True)
        store.disarm()

    # APN written only when different (NVM)
    if modem.set_apn(cfg.apn_for(cfg.PLMN_HOME)):
        log("APN changed -> CFUN cycle to apply it")
        modem.cfun_cycle()
        modem.wait_reg(120)

    # --- ESCALATION AT START, before any measuring -----------------------
    stage = fsm.rescue_stage(silence_s(time.ticks_ms()),
                             store.boots_since_ok(), RESCUE_LIMITS)
    if stage > 0:
        log("Start: silence %s, %d boots without success -> rescue stage %d"
            % (fmt_s(silence_s(time.ticks_ms())), store.boots_since_ok(),
               stage))
        modem.upload_ca(modes.CA_LOCAL, modes.CA_UFS)
        modem.tls_setup(modes.CA_UFS)
        rescue(modem, tx, stage, "start", ctx)
        ctx["rescue"] = STATE["rescues"]

    if modem.wait_reg(180) is None:
        log("No network -> widest setting")
        if not modem.widest(180):
            log("Not even the widest setting helped -- reset in 60 s")
            restart("no_net", wait_s=60)
    modem.activate_pdp()
    if modem.sync_rtc():
        store.health_rtc_synced()      # F1: a publish before the sync
    if crumb0 and why == "wdt":
        # S3: sent with the first flush of cycle A (after the RTC sync)
        log("CRASH: the watchdog ended the previous run at %s/%s (%s), "
            "up %s s" % (crumb0.get("mode"), crumb0.get("step"),
                         crumb0.get("detail"), crumb0.get("up_s")))
        store.pending_append(json.dumps(crash_msg(crumb0, why)))
    modes.gnss_restore()               # mode G once a day, not per boot
    modem.upload_ca(modes.CA_LOCAL, modes.CA_UFS)
    modem.tls_setup(modes.CA_UFS)

    # gpsOneXTRA: written only when different, effective after restart
    if cfg.GNSS_ENABLED and modes.XTRA_ENABLED:
        try:
            if modem.xtra_enable(True, modes.XTRA_FILE_SIZE):
                log("XTRA enabled -> CFUN cycle to apply it")
                modem.cfun_cycle()
                modem.wait_reg(120)
        except Exception as e:
            log("XTRA: %s -- continuing without it" % e)

    # --- rotation of the country the module is in (B4) ------------------
    plmn0 = modem.registered_plmn()
    rat0 = modem.current_rat() or modem.get_rat_cfg()
    if not plmn0:
        log("Start: serving network unknown -- home country assumed")
    rot = country_rotation(ctx, plmn0 or cfg.PLMN_HOME)
    STATE["rot"] = rot
    slot = None
    if rot["combos"] and fsm.rotation_find(rot, plmn0, rat0) \
            and not store.rat_absent(plmn0, rat0) \
            and resume_lock(modem, plmn0, rat0):
        # already on a listed combo, now LOCKED (S4): no switch, a slot
        log("Resuming on combo %s/%s (slot without a switch)" % (plmn0, rat0))
        slot = fsm.new_slot(plmn0, rat0, time.ticks_ms(), cfg.INTERVAL_A_S,
                            1, cfg.in_table(plmn0, rat0))
        slot["want_plmn"], slot["want_rat"] = plmn0, rat0
        slot["pinned"] = True
        slot["first"] = profile_needed(plmn0, rat0)
        rot["idx"] = 1
        meter.reset()
    if slot is None:
        slot = next_combo(ctx, rot)
    slot_ref[0] = STATE["slot"] = slot
    log("Resuming at seq=%d" % ctx["seq"])
    set_doing("A")

    # =====================================================================
    #  MAIN LOOP
    # =====================================================================
    while True:
        try:
            now = time.ticks_ms()
            act = fsm.next_mode(now, slot, due_modes(slot), STATE["disabled"],
                                cfg.SLOT_S, cfg.SLOT_FAIL_LIMIT,
                                cfg.SLOT_FIRST_MIN_S)

            if act == "rotate":
                # only "registration impossible" counts, not a failed publish
                k = fsm.rotation_current(rot)
                if k is not None:
                    fsm.rotation_result(rot, k, slot["reg_fail"] == 0)
                log("Slot %s/%s done: A ok=%d fail=%d, modes=%s%s"
                    % (slot["plmn"], slot["rat"], slot["a_ok"],
                       slot["a_fail"], ",".join(slot["done"]) or "-",
                       " (first round)" if slot.get("first") else ""))
                # B4: another country (border crossed, rescue) -> its list
                # D4: or the foreign network the module saw but could not
                # register on with the home lock
                cur = modem.registered_plmn() or slot.get("foreign_plmn")
                if cur and cfg.mcc_of(cur) != rot.get("mcc"):
                    log("COUNTRY: MCC %s -> %s" % (rot.get("mcc"),
                                                  cfg.mcc_of(cur)))
                    rot = STATE["rot"] = country_rotation(ctx, cur)
                slot = next_combo(ctx, rot)
                slot_ref[0] = STATE["slot"] = slot

            elif act in ("P", "C", "B", "G"):
                run_mode(ctx, slot, act)
                fsm.after_mode(slot, act, time.ticks_ms(), cfg.INTERVAL_A_S)

            elif act == "A":
                ok, ctx["prev"] = modes.cycle_a(ctx, slot, ctx["prev"])
                fsm.after_mode(slot, "A", time.ticks_ms(), cfg.INTERVAL_A_S,
                               ok)
                # F1: no NITZ time at start -> try again after every A
                if ok is True and not util.epoch_valid() \
                        and modem.sync_rtc():
                    log("RTC synced late (after cycle A)")
                    store.health_rtc_synced()
                # failures IN A ROW live in ctx, not in the slot: rotation
                # resets the slot and the restart must stay reachable
                if ok is True:
                    ctx["a_fail_row"] = 0
                    if not ctx.get("a_ok_first"):
                        ctx["a_ok_first"] = True
                        # only now it is sure the node works
                        arm_wdt()
                        slot = rebase_slot(ctx, slot, rot)
                        slot_ref[0] = STATE["slot"] = slot
                elif ok is False:
                    ctx["a_fail_row"] = ctx.get("a_fail_row", 0) + 1
            else:
                set_doing("idle")

            # --- safety nets ------------------------------------------------
            # silence is the last net independent of any failure counter
            stage = rescue_needed(time.ticks_ms())
            if STATE.pop("req_rescue", 0):
                stage = max(1, stage)
            if stage > 0:
                rescue(modem, tx, stage, "silence", ctx)
                ctx["rescue"] = STATE["rescues"]
                meter.reset()
                # after a rescue the node is in the WIDEST setting: new slot
                # from what the module reports, and SHORTENED to 15 min
                slot = fsm.new_slot(modem.registered_plmn() or "unknown",
                                    modem.current_rat() or slot["rat"],
                                    time.ticks_ms(), cfg.INTERVAL_A_S,
                                    slot.get("idx", 0))
                after_rescue_s = min(cfg.SLOT_S, 15 * 60)
                slot["t0"] = time.ticks_add(
                    time.ticks_ms(), -(cfg.SLOT_S - after_rescue_s) * 1000)
                slot_ref[0] = STATE["slot"] = slot

            if ctx.get("a_fail_row", 0) >= cfg.RESET_AT_FAILS:
                if modem.pulses_exhausted():
                    # S7: the restart would only bypass the pulse budget
                    if ctx["a_fail_row"] == cfg.RESET_AT_FAILS:
                        log("%dx failed A cycles, pulse budget exhausted "
                            "-- no restart (S7)" % ctx["a_fail_row"])
                else:
                    log("%dx failed A cycles in a row -> restart"
                        % ctx["a_fail_row"])
                    restart("a_fails", wait_s=5, ctx=ctx)

            service_site(ctx, slot)
            service_revive(ctx, slot)
            report_revives(ctx, slot)
            service_at(ctx)
            service_urc(ctx)
            service_ble(ctx, slot, btn, btn_st)
            meter.sample()
            wdt_tick()
            time.sleep_ms(int(1000 / modes.SAMPLE_HZ))
        except Exception as e:
            # counters live in the slot: an UnboundLocalError here would
            # fall out of the loop and stop the node until power-off
            log("Unhandled error:", e)
            try:
                slot["a_fail"] += 1
            except Exception:
                pass
            nap(10)


run()
