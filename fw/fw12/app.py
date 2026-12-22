# app.py -- the node: start-up and the main loop.
# Role: start the node in a fixed order (boot -> modem_up -> net_up ->
#   first_slot) and run the main loop: one step of the slot planner, the
#   safety nets, the services between the modes, 10 Hz current sampling.
# Does not: measure (mode_*), decide what is due (plan, rotation), talk AT
#   (bg95 and its layers), rescue (rescue) -- it only calls them.
# Public: run() -- the module ends with run(), so `import app` (the main.py
#   launcher on the FS) starts the node.
# Called by: main.py on the FS (import app); nothing imports app.
import json
import time

import board
import config as cfg
import mode_a
import mode_g
import plan
import report
import store
import util
from bg95 import BG95
from ble_cmd import (ble_setup, report_revives, service_at, service_ble,
                     service_revive, service_site, service_urc)
from meter import EnergyMeter
from rescue import (RESCUE_LIMITS, T_START, fmt_s, rescue, rescue_needed,
                    restart, silence_s)
from rotation import (STATE, country_rotation, due_modes, fast_a,
                      next_combo, profile_needed, rebase_slot, run_mode,
                      set_doing, slot_close)
from startup import (RESET_CAUSE, arm_wdt, crash_msg, reset_reason,
                     resume_lock, start_checks, start_modem, wdt_tick)
from tx import Sender
from util import TICK, log, nap, now_epoch


SAMPLE_HZ = 10                # current sampling between cycles


def run():
    """The node. Ctrl+C (KeyboardInterrupt itself, not a simulated reset)
    = a human at the REPL -- the next boot is not counted as a failed
    one."""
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
    """Start in this order, then loop forever. The current slot and
    rotation live in STATE["slot"] / STATE["rot"] (slot_ref[0] = the
    slot for tick())."""
    ctx, crumb0, btn, btn_st, slot_ref = boot()
    why = modem_up(ctx)
    net_up(ctx, crumb0, why)
    first_slot(ctx, slot_ref)
    loop(ctx, btn, btn_st, slot_ref)


def boot():
    """State from the flash, start checks, the sensors, BLE and the button,
    tick(). Returns (ctx, crumb0, btn, btn_st, slot_ref)."""
    T_START[0] = time.ticks_ms()
    # the previous run's last step (breadcrumb), BEFORE anything writes a
    # new one
    crumb0 = util.crumb_take()
    set_doing("start")
    boots = store.boot_count()
    h = store.health_boot()
    store.pending_recover()
    start_checks(boots, h)
    # the frozen build and what the FS shadows (ops.shadow)
    fz = util.frozen_info()
    if fz:
        log("FROZEN build %s (MicroPython %s): %d modules"
            % (fz.get("utc"), fz.get("mp"), fz["n"]))
        for m in fz["shadow"]:
            log("!! FS shadows frozen %s (%s.py / %s.mpy in the FS root)"
                % (m, m, m))

    bme = board.bme()
    meter = EnergyMeter(board.meter())
    STATE["ble"] = ble_setup()
    btn = None
    if cfg.BUTTON_PIN is not None:
        # GP20 on the breadboard -- a missing pin never stops the node
        try:
            btn = board.button()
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
        board.led_tick()               # board 2A: a running blink()
        if STATE["ble"] is not None:
            try:
                service_ble(ctx, slot_ref[0] or {}, btn, btn_st)
            except Exception:
                pass
    TICK[0] = _tick
    util.BB_HOOK[0] = store.bb_write   # log lines to flash while armed
    return ctx, crumb0, btn, btn_st, slot_ref


def modem_up(ctx):
    """The modem object and the sender, the reset reason, the module start,
    the cleanup after a run that ended armed, the APN. Returns the reset
    reason ("wdt", "power", ...)."""
    meter = ctx["meter"]
    modem = BG95(log=log, tick=TICK[0], sample=meter.sample)
    ctx["modem"] = modem
    # the pulse budget survives a restart (health.json)
    modem.pulses_load(store.pulses_load(), now_epoch())
    modem.pulse_save = lambda m: store.pulses_save(
        m.pulses_epochs(now_epoch()))
    tx = Sender(modem)
    tx.ctx = ctx                       # boots / seq for the batch id
    ctx["tx"] = tx

    armed = store.was_armed()          # read BEFORE init(): also for modem_silent
    # why this boot happened -- only in the FIRST telemetry
    why = reset_reason(store.reset_why_pop(), RESET_CAUSE[0])
    log("Reset reason: %s (reset_cause=%s)" % (why, RESET_CAUSE[0]))
    ctx["boot_ops"] = {"reset_why": why,
                       "reset_cause": RESET_CAUSE[0]
                       if RESET_CAUSE[0] is not None else -1}
    if armed:
        ctx["boot_ops"]["armed"] = str(armed)[:40]
        ctx["boot_ops"]["bb_tail"] = store.bb_tail(700)

    # 35 silent starts never tried more than 550 ms; a module hung in '>'
    # needs Esc, a stuck baseband RESET_N. One RESET_N per boot; boots are
    # >= 60 s apart.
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
    return why


def net_up(ctx, crumb0, why):
    """Rescue at start (before any measuring), registration or the widest
    setting, PDP, RTC, the crash message of a watchdog reset, TLS, XTRA."""
    modem, tx = ctx["modem"], ctx["tx"]
    # --- ESCALATION AT START, before any measuring -----------------------
    stage = plan.rescue_stage(silence_s(time.ticks_ms()),
                              store.boots_since_ok(), RESCUE_LIMITS)
    if stage > 0:
        log("Start: silence %s, %d boots without success -> rescue stage %d"
            % (fmt_s(silence_s(time.ticks_ms())), store.boots_since_ok(),
               stage))
        modem.upload_ca(report.CA_LOCAL, report.CA_UFS)
        modem.tls_setup(report.CA_UFS)
        rescue(modem, tx, stage, "start", ctx)
        ctx["rescue"] = STATE["rescues"]

    if modem.wait_reg(180) is None:
        log("No network -> widest setting")
        if not modem.widest(180):
            log("Not even the widest setting helped -- reset in 60 s")
            restart("no_net", wait_s=60)
    modem.activate_pdp()
    if modem.sync_rtc():
        store.health_rtc_synced()      # a publish before the sync
    if crumb0 and why == "wdt":
        # sent with the first flush of cycle A (after the RTC sync)
        log("CRASH: the watchdog ended the previous run at %s/%s (%s), "
            "up %s s" % (crumb0.get("mode"), crumb0.get("step"),
                         crumb0.get("detail"), crumb0.get("up_s")))
        store.pending_append(json.dumps(crash_msg(crumb0, why)))
    mode_g.gnss_restore()               # mode G once a day, not per boot
    modem.upload_ca(report.CA_LOCAL, report.CA_UFS)
    modem.tls_setup(report.CA_UFS)

    # gpsOneXTRA: written only when different, effective after restart
    if cfg.GNSS_ENABLED and mode_g.XTRA_ENABLED:
        try:
            if modem.xtra_enable(True, mode_g.XTRA_FILE_SIZE):
                log("XTRA enabled -> CFUN cycle to apply it")
                modem.cfun_cycle()
                modem.wait_reg(120)
        except Exception as e:
            log("XTRA: %s -- continuing without it" % e)


def first_slot(ctx, slot_ref):
    """The rotation of the country the module is in; resume on the current
    combo when it is listed (locked, no switch), else switch to the next
    one. Sets STATE["rot"] and STATE["slot"]."""
    modem, meter = ctx["modem"], ctx["meter"]
    # --- rotation of the country the module is in ------------------------
    plmn0 = modem.registered_plmn()
    rat0 = modem.current_rat() or modem.get_rat_cfg()
    if not plmn0:
        log("Start: serving network unknown -- home country assumed")
    rot = country_rotation(ctx, plmn0 or cfg.PLMN_HOME)
    STATE["rot"] = rot
    slot = None
    if rot["combos"] and plan.rotation_find(rot, plmn0, rat0) \
            and not store.rat_absent(plmn0, rat0) \
            and resume_lock(modem, plmn0, rat0):
        # already on a listed combo, now LOCKED: no switch, a slot
        log("Resuming on combo %s/%s (slot without a switch)" % (plmn0, rat0))
        slot = plan.new_slot(plmn0, rat0, time.ticks_ms(), cfg.INTERVAL_A_S,
                             1, cfg.in_table(plmn0, rat0))
        slot["want_plmn"], slot["want_rat"] = plmn0, rat0
        slot["pinned"] = True
        slot["first"] = profile_needed(plmn0, rat0)
        rot["idx"] = 1
        meter.reset()
        fast_a(slot)                    # R5
    if slot is None:
        slot = next_combo(ctx, rot)
    slot_ref[0] = STATE["slot"] = slot
    log("Resuming at seq=%d" % ctx["seq"])
    set_doing("A")


def loop(ctx, btn, btn_st, slot_ref):
    """MAIN LOOP: one step of the planner, the safety nets, the services
    between the modes, then 1 / SAMPLE_HZ s. An error costs the slot one
    failed A and 10 s, never the loop."""
    meter = ctx["meter"]
    while True:
        try:
            step(ctx, slot_ref)
            safety_nets(ctx, slot_ref)
            slot = STATE["slot"]
            service_site(ctx, slot)
            service_revive(ctx, slot)
            report_revives(ctx, slot)
            service_at(ctx)
            service_urc(ctx)
            service_ble(ctx, slot, btn, btn_st)
            meter.sample()
            wdt_tick()
            time.sleep_ms(int(1000 / SAMPLE_HZ))
        except Exception as e:
            # counters live in the slot: an UnboundLocalError here would
            # fall out of the loop and stop the node until power-off
            log("Unhandled error:", e)
            slot = STATE["slot"]           # = the slot of this pass
            try:
                slot["a_fail"] += 1
            except Exception:
                pass
            nap(10)


def step(ctx, slot_ref):
    """What the planner says is due now: rotate, a mode, cycle A or idle."""
    modem = ctx["modem"]
    rot, slot = STATE["rot"], STATE["slot"]
    now = time.ticks_ms()
    act = plan.next_mode(now, slot, due_modes(slot), STATE["disabled"],
                         cfg.SLOT_S, cfg.SLOT_FAIL_LIMIT,
                         cfg.SLOT_FIRST_MIN_S)

    if act == "rotate":
        # only "registration impossible" counts, not a failed publish
        k = plan.rotation_current(rot)
        if k is not None:
            plan.rotation_result(rot, k, slot["reg_fail"] == 0)
        log("Slot %s/%s done: A ok=%d fail=%d, modes=%s%s"
            % (slot["plmn"], slot["rat"], slot["a_ok"],
               slot["a_fail"], ",".join(slot["done"]) or "-",
               " (first round)" if slot.get("first") else ""))
        # another country (border crossed, rescue) -> its list; or the
        # foreign network the module saw but could not register on with
        # the home lock
        cur = modem.registered_plmn() or slot.get("foreign_plmn")
        if cur and cfg.mcc_of(cur) != rot.get("mcc"):
            log("COUNTRY: MCC %s -> %s" % (rot.get("mcc"),
                                          cfg.mcc_of(cur)))
            rot = STATE["rot"] = country_rotation(ctx, cur)
        slot_close(ctx, slot, "rotate")  # R4: before the switch drops prev
        slot = next_combo(ctx, rot)
        slot_ref[0] = STATE["slot"] = slot

    elif act in ("P", "C", "B", "G", "N", "T"):
        run_mode(ctx, slot, act)
        plan.after_mode(slot, act, time.ticks_ms(), cfg.INTERVAL_A_S,
                        first_s=mode_a.MIN_WINDOW_S
                        if getattr(cfg, "FIRST_A_FAST", True) else None)

    elif act == "A":
        ok, ctx["prev"] = mode_a.cycle_a(ctx, slot, ctx["prev"])
        plan.after_mode(slot, "A", time.ticks_ms(), cfg.INTERVAL_A_S,
                        ok)
        # no NITZ time at start -> try again after every A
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


def safety_nets(ctx, slot_ref):
    """Silence (the last net, independent of any failure counter) and a
    BLE rescue request -> rescue + a new shortened slot; failed A cycles
    in a row -> restart (unless the pulse budget is exhausted)."""
    modem, tx, meter = ctx["modem"], ctx["tx"], ctx["meter"]
    slot = STATE["slot"]
    stage = rescue_needed(time.ticks_ms())
    if STATE.pop("req_rescue", 0):
        stage = max(1, stage)
    if stage > 0:
        rescue(modem, tx, stage, "silence", ctx)
        ctx["rescue"] = STATE["rescues"]
        meter.reset()
        # after a rescue the node is in the WIDEST setting: new slot
        # from what the module reports, and SHORTENED to 15 min
        slot = plan.new_slot(modem.registered_plmn() or "unknown",
                             modem.current_rat() or slot["rat"],
                             time.ticks_ms(), cfg.INTERVAL_A_S,
                             slot.get("idx", 0))
        after_rescue_s = min(cfg.SLOT_S, 15 * 60)
        slot["t0"] = time.ticks_add(
            time.ticks_ms(), -(cfg.SLOT_S - after_rescue_s) * 1000)
        slot_ref[0] = STATE["slot"] = slot

    if ctx.get("a_fail_row", 0) >= cfg.RESET_AT_FAILS:
        if modem.pulses_exhausted():
            # the restart would only bypass the pulse budget
            if ctx["a_fail_row"] == cfg.RESET_AT_FAILS:
                log("%dx failed A cycles, pulse budget exhausted "
                    "-- no restart (S7)" % ctx["a_fail_row"])
        else:
            log("%dx failed A cycles in a row -> restart"
                % ctx["a_fail_row"])
            restart("a_fails", wait_s=5, ctx=ctx)


run()
