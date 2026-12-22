# rescue.py -- silence, the rescue ladder, restart().
# Role: how long no data passed (silence_s), the stage it calls for, the
#   ladder 0-4 (revive a deaf module first; armed PSM, the manual lock,
#   the widest setting, the last working network, forget + module reboot
#   + restart), each stage verified BY A PUBLISH; restart() with the
#   reason written for the next boot.
# Does not: run in a mode -- only from app (start, the main loop).
# Public: rescue, rescue_needed, silence_s, restart, fmt_s, T_START,
#   RESCUE_LIMITS.
# Called by: app, startup (restart), ble_cmd (fmt_s).
import json
import time
from machine import reset

import config as cfg
import inact
import plan
import report
import store
import util
from rotation import STATE
from util import log, nap


# Rescue limits for plan.rescue_stage(), in this order.
RESCUE_LIMITS = (cfg.RESCUE_SILENT_1_S, cfg.RESCUE_SILENT_2_S,
                 cfg.RESCUE_SILENT_3_S, cfg.RESCUE_SILENT_4_S,
                 cfg.RESCUE_BOOTS_1, cfg.RESCUE_BOOTS_2,
                 cfg.RESCUE_BOOTS_3, cfg.RESCUE_BOOTS_4)


T_START = [None]        # ticks_ms of start -- see silence_s()


def fmt_s(v):
    """Seconds for the log; None = "-" (not "silence Nones")."""
    return "-" if v is None else "%ds" % v


def silence_s(now):
    """How long nothing went out, in s. From health.json normally; with an
    unsynced RTC (no stamp) from ticks since the last good publish of
    this run; with no successful publish yet, the time SINCE START (a node
    that never sent anything must still reach the rescue). A
    start after a REPL stop counts from the start until its first publish
    (two starts after a long REPL once ran rescue stage 1 at once)."""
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
    stage = plan.rescue_stage(silence_s(now), store.boots_since_ok(),
                             RESCUE_LIMITS)
    if stage <= 0:
        return 0
    last = STATE["rescue_at"]
    if last is not None and \
            time.ticks_diff(now, last) < cfg.RESCUE_COOLDOWN_S * 1000:
        return 0
    return max(stage, min(4, STATE["rescue_stage"] + 1))


def restart(why, wait_s=3, ctx=None):
    """The ONLY way the firmware restarts itself. The reason goes to
    flash first (reset_cause is 3 for machine.reset() AND the watchdog on
    RP2350, pitfall 99); unreported revive results go to pending."""
    log("RESTART (%s)" % why)
    store.reset_why_set(why)
    if ctx is not None:
        try:
            for m in report.revive_msgs(ctx, STATE.get("slot") or {}):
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


def _verify(modem, tx, why, step):
    """Did data pass? The rescue message of the stage is the data-path
    test (probe=True: not stored on failure)."""
    msg = report.base_msg({"plmn": None, "rat": None, "idx": 0}, "rescue")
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


def _rescue(modem, tx, stage, why, ctx=None):
    """Rescue ladder up to `stage`. Returns True on success. Every stage is
    verified BY A PUBLISH, not by a registration. It starts by REVIVING a
    deaf module: stages 1-3 are only AT commands, and they once talked to
    a deaf module for 3 hours."""
    log("=== RESCUE (%s), stage %d ===" % (why, stage))
    STATE["rescues"] += 1
    STATE["rescue_at"] = time.ticks_ms()
    STATE["rescue_stage"] = stage
    store.health_stage_set(stage)
    # flash flag: a crash during rescue must start with AT+COPS=0 next time
    store.arm("rescue:%d" % stage)

    def verify(step):
        return _verify(modem, tx, why, step)

    # --- is the module alive at all? ------------------------------------
    rv = modem.revive("rescue")
    if rv.get("level") != 0:
        store.deaf_mark()
    if rv.get("stop") == "rate_limited":
        # a restart would only bypass the pulse budget
        log("RESCUE: pulse budget exhausted -- no restart, waiting (S7)")
        store.disarm()
        return False
    if rv.get("level") == -1:
        # AT into a dead module makes no sense: skip stages 1-3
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
                              ping_host=inact.INACT_PING_HOST)
        if r.get("ok") and verify(3):
            store.disarm()
            return True
        modem.unpin(120)
    if stage < 4:
        store.disarm()
        return False

    # --- 4) forget everything and restart ----------------------------------
    return _rescue_stage4(modem, ctx)


def _rescue_stage4(modem, ctx):
    """Stage 4: after a deaf module restart with plmn_good kept (the
    NETWORK was fine); else forget the last working network and -- when
    there was one -- reboot the module and restart the Pico; with nothing
    to forget only the widest setting (no reboot loop in a long outage)."""
    if store.deaf():
        # the NETWORK was fine, the module was deaf -- keep plmn_good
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
        # the module answers but data do not pass -- reboot the MODULE
        # too (a Pico reset never touches it): AT+CFUN=1,1, else RESET_N
        modem.module_reboot(120)
        restart("rescue4", ctx=ctx)
    else:
        modem.widest(180)
    return False
