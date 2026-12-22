# mode_b.py -- mode B: the network snapshot of ONE combo.
# Role: a clean registration without PSM (connection metrics), the
#   inactivity timer, eDRX (+ the optional eDRX sleep test), then PSM
#   negotiated LAST: a granted PSM is left to SLEEP, watched (b_watch),
#   judged (sleepdet), woken by PWRKEY, and the snapshot leaves as the MO
#   message of a real "wake -> send" cycle; the board floor calibration
#   (AT+QPOWD) once a week. Also the requests and timeouts of a probe
#   point shared with C and P. 12.2 R7: the neighbour cells (AT+QENG=
#   "neighbourcell") once, awake.
# Does not: change network or RAT, wait for +QPSMTIMER, keep PSM on for A.
# Public: snapshot_b(ctx, slot); REQ_TAU_S, MEASURE_ACT_S, PSM_REG_TIMEOUT_S,
#   PSM_RETRIES, PROBE_REG_TIMEOUT_S; _sleep_bailout(modem).
# Called by: rotation.run_mode (B); c_points (ACT_LOW: _sleep_bailout,
#   requests), mode_c and mode_p (timeouts), mode_t (bail-out, timeouts).
import gc
import time

import config as cfg
import sleepdet
import store
import util
from atparse import psm_why, qeng_neighbours
from b_watch import _diag2, _diag_none, _sleep_watch, _spikes
from inact import INACT_TRIGGER, inact_measure, inact_primary
from report import FW_VER, base_msg, fail_msg, label_msg
from timers import edrx_seconds, ptw_seconds
from util import log, tick


# No expected network values here (abroad they were noise): the paging
# period is measured without a prior (sleepdet.idle_period).

# ---- mode B: requests ----------------------------------------------------
REQ_TAU_S = 4200
# eDRX/PTW use different tables per RAT; both give 81.92 s / 10.24 s.
REQ_EDRX = {"nbiot": "0101", "catm": "0101"}
REQ_PTW = {"nbiot": "0011", "catm": "0111"}

# Fixed Active Time request. LONGER is strictly safer: Active is the time
# the module stays AWAKE after RRC release -- a wider window to disable PSM.
MEASURE_ACT_S = 120

# Wait for registration WITH PSM ARMED. Must be SHORTER than the window to
# sleep (inactivity + granted Active); 180 s once let the module sleep.
PSM_REG_TIMEOUT_S = 45
PSM_RETRIES = 1               # retry ONLY on why == "reg_timeout"
PROBE_REG_TIMEOUT_S = 180

# ---- mode B: the real PSM sleep ------------------------------------------
# A granted Active above SLEEP_MAX_ACT_S is not watched in B (B requests
# 120 s). The board floor: AT+QPOWD, the first CALIB_SETTLE_S are the
# switch-off transient, then CALIB_WATCH_S.
SLEEP_MAX_ACT_S = 600
CALIB_SETTLE_S = 3
CALIB_WATCH_S = 20
EDRX_WATCH_MAX_S = 600


# =========================================================================
#  MODE B -- network snapshot of ONE combo
# =========================================================================
def snapshot_b(ctx, slot):
    """Snapshot of the current combo. Returns a result dict.

    Order is a SAFETY requirement: everything a sleeping module cannot do
    comes first; PSM is negotiated LAST. eDRX runs BEFORE PSM, and a PSM
    the network GRANTED is not switched off: the module is left to sleep
    and watched (UART read-only), PWRKEY wakes it and the snapshot leaves
    as the MO message of a real "wake -> send" cycle; only then CPSMS=0
    (A cycles stay without PSM). The blocks sleep and calib describe the
    sleep and the board floor."""
    modem, meter, tx = ctx["modem"], ctx["meter"], ctx["tx"]
    log("B: snapshot start (%s/%s)" % (slot["plmn"], slot["rat"]))
    snap = base_msg(slot, "network_snapshot")
    meter.reset()

    # --- 0) the board floor, once per piece and week ---------------------
    if cfg.B_SLEEP_ENABLED and store.calib_due(cfg.BOARD_ID, cfg.SENSOR_ID,
                                               cfg.CALIB_PERIOD_S):
        snap["calib"] = calib_floor(ctx)

    # --- 1) clean registration WITHOUT PSM -> connection metrics ---------
    modem.psm_disable()
    modem.edrx_disable()
    modem.cfun_cycle()
    det = modem.wait_reg_urc(PROBE_REG_TIMEOUT_S)
    if det["t"] is None:
        log("B: re-registration failed (%s/%s)" % (slot["plmn"], slot["rat"]))
        # why -- CEREG? (reject cause), QENG, QCSQ while the radio is on
        d = modem.reg_diag_pre()
        d.update(modem.reg_diag_post())
        modem.cfun_cycle()
        modem.wait_reg()
        modem.activate_pdp()
        slot["reg_fail"] += 1
        tx.send(fail_msg("B", slot, "no_reg", {"diag": d}), "B")
        return {"ok": False, "why": "no_reg"}
    pdp_ok = modem.activate_pdp()
    net_b = label_msg(modem, slot, snap)  # read the network AFTER cfun_cycle
    # the cell of B's own registration -- inactivity per cell without
    # pairing to a telemetry (TM NB 2.9 -> 3.7 s on one cell)
    cell = dict([(k, net_b[k]) for k in ("cellid", "tac", "earfcn")
                 if net_b.get(k) is not None])
    if cell:
        snap["net"] = cell
    if getattr(cfg, "QENG_A", True):    # R7: the neighbour cells, once in B
        nb = qeng_neighbours(modem.at('AT+QENG="neighbourcell"', wait=1.0,
                                      expect=None))
        if nb is not None:
            snap["nb"] = nb
    snap["conn"] = {"pdp_ok": pdp_ok}
    if det.get("t_register_s") is not None:
        snap["conn"]["t_register_s"] = det["t_register_s"]

    # --- 2) inactivity timer -- PSM is off, the module cannot sleep ------
    _b_inact(modem, snap)

    # --- 3) eDRX -- PSM is off since step 1 (eDRX before PSM) ------------
    _b_edrx(ctx, slot, snap)

    # --- 4) PSM: negotiate; granted -> SLEEP, wake, send ------------------
    sent = _b_psm(ctx, slot, snap)

    # --- 5) send -- unless it left as the MO message after the wake -------
    if not sent:
        _b_label_end(modem, slot, snap)
        snap["pwr"] = meter.stats()
        log("B: snapshot cost %.0f mJ in %.0f s"
            % (snap["pwr"]["e_mj"], snap["pwr"]["win_s"]))
        ok, _ = tx.send(snap, "B")
        log("B: snapshot %s (%s/%s)"
            % ("sent" if ok else "stored to pending", snap["plmn"],
               snap["rat"]))
    return {"ok": True, "plmn": snap["plmn"], "rat": snap["rat"],
            "sleep": (snap.get("sleep") or {}).get("verdict")}


def _b_inact(modem, snap):
    """Step 2: the inactivity timer by the primary method (and by MQTT too
    when INACT_TRIGGER is "both")."""
    prim = inact_primary()
    snap["timers"] = {"rrc_events": 0, "why": "ok", "trigger": prim}
    t_inact, rrc_ev, why = inact_measure(modem, prim, snap["conn"])
    snap["timers"]["rrc_events"] = rrc_ev
    snap["timers"]["why"] = why
    if t_inact is not None:
        # no delta against an expected value (abroad it is noise)
        snap["timers"]["inactivity_s"] = round(t_inact, 2)
    log("B: inactivity=%s s (%s), rrc_events=%d, %s"
        % (snap["timers"].get("inactivity_s"), prim, rrc_ev, why))
    if rrc_ev > 1:
        log("B: NOTE: %d RRC releases in the window -- not a clean sample"
            % rrc_ev)
    if INACT_TRIGGER == "both":
        t2, ev2, _w2 = inact_measure(modem, "mqtt", snap["conn"])
        snap["timers"]["mqtt_rrc_events"] = ev2
        if t2 is not None:
            snap["timers"]["inactivity_mqtt_s"] = round(t2, 2)
            if t_inact is not None:
                snap["timers"]["method_delta_s"] = round(t_inact - t2, 2)


def _b_edrx(ctx, slot, snap):
    """Step 3: the eDRX request and what was granted; the eDRX sleep test
    (EDRX_SLEEP_TEST); eDRX off again for the PSM point."""
    modem = ctx["modem"]
    rat_now = snap["rat"] if snap["rat"] in REQ_EDRX else slot["rat"]
    req_edrx, req_ptw = REQ_EDRX[rat_now], REQ_PTW[rat_now]
    r = modem.probe_edrx(req_edrx, req_ptw, rat_now, PROBE_REG_TIMEOUT_S,
                         flush_psm=False)
    snap["edrx"] = {"req_edrx_s": edrx_seconds(req_edrx, rat_now),
                    "req_ptw_s": ptw_seconds(req_ptw, rat_now),
                    "req_edrx_bits": req_edrx, "req_ptw_bits": req_ptw}
    snap["edrx"]["why"] = r.get("why", "?")
    for k in ("granted_edrx_s", "granted_ptw_s", "req_cmd",
              "granted_edrx_bits", "granted_ptw_bits", "edrx_act_type",
              "granted_edrx_s_std", "granted_ptw_s_std"):
        if r.get(k) is not None:
            snap["edrx"][k] = r[k]
    if r.get("edrx_table_ambiguous"):
        snap["edrx"]["edrx_table_ambiguous"] = True
    es = edrx_sleep_b(ctx, slot, r)
    if es:
        snap["edrx_sleep"] = es
    # off for the PSM point; its own CFUN cycle applies it (no extra one)
    modem.edrx_disable()


def _b_psm(ctx, slot, snap):
    """Step 4: PSM negotiated; granted and allowed -> the sleep, the wake
    and the snapshot as the MO message (psm_sleep_b); then probe_restore
    and the anomaly messages. Returns True when the snapshot already left."""
    modem, tx = ctx["modem"], ctx["tx"]
    snap["psm"] = {"req_tau_s": REQ_TAU_S, "req_act_s": MEASURE_ACT_S}
    keep, skip_why = sleep_allowed(modem)
    log("B: negotiating PSM (TAU %s s, Active %s s)%s"
        % (REQ_TAU_S, MEASURE_ACT_S, " -- sleep allowed" if keep else
           " -- no sleep (%s)" % skip_why))
    store.arm("psm:B:%s" % slot["rat"])
    # from keep_if_granted to the verified CPSMS=0 of probe_restore()
    # nothing may leave the module asleep with CPSMS=1 -- any exception
    # wakes it, disables PSM and goes on to run_mode
    done = False
    try:
        r = modem.probe_psm_seconds(REQ_TAU_S, MEASURE_ACT_S,
                                    PSM_REG_TIMEOUT_S, PSM_RETRIES,
                                    keep_if_granted=keep)
        if r.get("open") and \
                (r.get("granted_act_s") or 0) > SLEEP_MAX_ACT_S:
            log("B: granted Active %s s > %d s -- no sleep watch in B"
                % (r.get("granted_act_s"), SLEEP_MAX_ACT_S))
            skip_why = "act_long"
            r = modem.psm_point_close(r)
        _psm_fields(snap, r)
        sent = False
        if r.get("open"):
            sent = psm_sleep_b(ctx, slot, snap, r)
        else:
            snap["sleep"] = {"sensor": cfg.SENSOR_ID,
                             "verdict": "not_tried" if r.get("nw_granted")
                             else "not_requested"}
            if r.get("nw_granted") and skip_why:
                snap["sleep"]["why"] = skip_why
        store.disarm()
        # the radio is OFF (or PSM still armed after a wake): restore first
        t_r = time.ticks_ms()
        log("B: probe_restore start")
        store.arm("restore:B")
        ok_r = modem.probe_restore(PROBE_REG_TIMEOUT_S)
        store.disarm()
        done = True
    finally:
        if not done:
            _sleep_bailout(modem)
    log("B: probe_restore %s in %d ms"
        % ("ok" if ok_r else "FAILED", time.ticks_diff(time.ticks_ms(), t_r)))
    # the ACT_LOW gate: the module slept, PWRKEY woke it, CPSMS=0 READ
    if ok_r and (snap.get("sleep") or {}).get("wake_by") == "pwrkey" \
            and not store.psm_wake_ok(cfg.BOARD_ID) \
            and modem.psm_mode() == 0:
        store.psm_wake_mark(cfg.BOARD_ID)
    if not ok_r:
        d = getattr(modem, "last_restore_diag", None)
        tx.send(fail_msg("B", slot, "restore_failed",
                         {"diag": d} if d else None), "B")
    if r.get("why") == "psm_disable_failed":
        tx.send(fail_msg("B", slot, "psm_disable_failed",
                         {"disable_why": r.get("disable_why")}), "B")
    sl = snap.get("sleep") or {}
    if sl.get("verdict") == "urc_only":
        # the module says PSM and the current did not drop -- an anomaly
        # with its own message (mode_fail), not only a verdict
        tx.send(fail_msg("B", slot, "urc_only", {"sleep": dict(
            (k, sl[k]) for k in ("e1_t_s", "i_idle_med_ma", "i_plato_ma",
                                 "hw_floor_ma", "drop_ma", "e2_mode",
                                 "sensor") if sl.get(k) is not None)}), "B")
    return sent


def _sleep_bailout(modem):
    """An exception in a sleep phase (pitfall 142). The module may sleep
    with CPSMS=1 and nobody else wakes it (only A did, through
    psm_recover). PWRKEY (psm_wake, revive if it does not answer) ->
    CPSMS=0 verified by reading -> a new registration (CPSMS=0 applies from
    the next one, pitfall 4) -> disarm. Every step guarded: the original
    exception goes on from the caller's finally."""
    util.crumb("b_sleep", 9)
    log("B: !! exception in the sleep phase -- wake, CPSMS=0, restore")
    ok = False
    try:
        awake = modem.at_ready(tries=2)
        if not awake:
            try:
                awake = modem.psm_wake().get("ok")
            except Exception as e:      # the wake itself may be the fault
                log("B: !! psm_wake after the exception: %r" % (e,))
            if not awake:
                modem.revive("b_sleep_exc")
        ok = modem.psm_disable()        # verified by AT+CPSMS?
        log("B: CPSMS=0 %s" % ("verified" if ok else "NOT verified"))
    except Exception as e:
        log("B: !! wake / CPSMS=0 after the exception: %r" % (e,))
    if ok:
        try:
            modem.cfun_cycle()
            modem.wait_reg(PROBE_REG_TIMEOUT_S)
            modem.activate_pdp()
        except Exception as e:
            log("B: !! restore after the exception: %r" % (e,))
    store.disarm()


def _psm_fields(snap, r):
    """psm.*: granted from the +CEREG bits, confirmed by AT+QPSMS? (B does
    not wait for +QPSMTIMER), and the confirmation flags."""
    for k in ("granted_tau_s", "granted_act_s", "t_register_s",
              "granted_src", "bits_src", "nw_tau_s", "nw_act_s",
              "timer_tau_s", "timer_act_s", "disable_why",
              "edrx_disable_why", "t_to_psm_s", "psm_by",
              "reg_how", "cereg_raw"):
        if r.get(k) is not None:
            snap["psm"][k] = r[k]
    snap["psm"]["why"] = r.get("why") or psm_why(r)
    for k in ("disable_ok", "edrx_disable_ok", "nw_match", "timer_seen",
              "timer_match", "cfun_ok", "nw_granted", "qpsms_ok",
              "psm_entered", "edrx_pre_skip", "psm_silent",
              "cereg_blind", "tau_legacy"):
        if r.get(k) is not None:
            snap["psm"][k] = bool(r[k])
    if r.get("diag"):
        snap["psm"]["diag"] = r["diag"]  # why no registration
    if r.get("attempts", 1) > 1:
        snap["psm"]["attempts"] = r["attempts"]


def _b_label_end(modem, slot, snap):
    """The label is NOT overwritten at the end; the end reading is only
    COMPARED (plmn_changed) -- wrong labels once came from overwriting."""
    plmn_meas = snap.get("plmn")
    if plmn_meas in (None, "unknown"):
        label_msg(modem, slot, snap)      # unknown at the start
        return
    plmn_after = modem.registered_plmn() or "unknown"
    if plmn_after != plmn_meas:
        log("B: !! FINDING: %s at start, %s at the end -- label stays %s"
            % (plmn_meas, plmn_after, plmn_meas))
        snap["plmn_changed"] = True
        snap["plmn_after"] = plmn_after


def sleep_allowed(modem):
    """May B leave the module asleep? Only with PWRKEY wired and a pulse in
    the budget -- a module nobody can wake sleeps until its TAU (4 h on VF
    NB-IoT). Returns (bool, why)."""
    if not cfg.B_SLEEP_ENABLED:
        return False, "disabled"
    if not modem.can_wake_psm():
        return False, "no_pwrkey"
    if not modem._pulse_ok("pwrkey"):
        return False, "pulse_budget"
    return True, None


def calib_floor(ctx):
    """The board's floor with the module OFF: AT+QPOWD=1, watch
    CALIB_SETTLE_S + CALIB_WATCH_S, PWRKEY 550 ms on (pulse budget).
    Written to calib.json only within CALIB_DRIFT_MA of the stored value; a
    drift needs a second measurement (next B). Returns the calib block."""
    modem, meter = ctx["modem"], ctx["meter"]
    c = {"method": "qpowd"}
    if not modem._pulse_ok("pwrkey"):
        c["why"] = "pulse_budget"
        return c
    log("B: board floor calibration -- AT+QPOWD, %d s watch, PWRKEY on"
        % CALIB_WATCH_S)
    e0, t0 = meter.e_mj, time.ticks_ms()
    fs = {}
    store.arm("calib")
    try:
        c["powered_down"] = modem.power_down()
        if not c["powered_down"] and modem.at_ready(tries=2):
            c["why"] = "no_power_down"
            return c
        obs = _sleep_watch(ctx, {"fixed_s": CALIB_SETTLE_S + CALIB_WATCH_S})
        gc.collect()
        try:
            fs = sleepdet.floor_stats(obs["bins"], CALIB_SETTLE_S)
        finally:
            obs["bins"].release()            # the pool back
        obs = None
        gc.collect()
        on = modem.power_on()
        if on.get("ok"):
            c["t_on_s"] = on.get("t_answer_s")
        else:
            rv = modem.revive("calib")
            c["power_on"] = "revive" if rv.get("ok") else "failed"
    finally:
        store.disarm()
    c["e_mj"] = round(meter.e_mj - e0, 1)
    c["t_s"] = round(time.ticks_diff(time.ticks_ms(), t0) / 1000.0, 1)
    if fs.get("hw_floor_ma") is None:
        c["why"] = "no_samples"
        return c
    upd = store.calib_update(cfg.BOARD_ID, cfg.SENSOR_ID, fs["hw_floor_ma"],
                             fs.get("sigma_ma"), "qpowd", FW_VER,
                             cfg.CALIB_DRIFT_MA, cfg.CALIB_REPEAT_MA)
    c.update(fs)
    c["drift"] = bool(upd.get("drift"))
    if upd.get("prev_ma") is not None:
        c["prev_ma"] = upd["prev_ma"]
    if upd.get("drift_confirmed"):
        c["drift_confirmed"] = True
    log("B: board floor %.2f mA (sigma %s, prev %s)%s"
        % (fs["hw_floor_ma"], fs.get("sigma_ma"), upd.get("prev_ma"),
           " -- DRIFT, not written" if upd.get("drift") else ""))
    return c


def psm_sleep_b(ctx, slot, snap, r):
    """The open PSM point of B (granted, armed, radio on): watch -> verdict
    (sleepdet) -> PWRKEY wake -> the same registration? -> the snapshot as
    the MO message (e_wake_send_mj goes into the next telemetry: a message
    cannot carry its own cost). A module that did NOT sleep and answers is
    closed (CPSMS=0 + CFUN=0) and the snapshot goes at the end. Returns
    True when the snapshot left (or went to pending)."""
    modem, meter = ctx["modem"], ctx["meter"]
    t3324 = r.get("granted_act_s")
    sl = snap["sleep"] = {"sensor": cfg.SENSOR_ID}
    cal = store.calib_get(cfg.BOARD_ID, cfg.SENSOR_ID)
    hw = cal.get("hw_floor_ma")
    ip0 = modem.pdp_ip()
    util.crumb("b_sleep", 1)
    log("B: PSM granted (TAU %s s, Active %s s, %s) -- the module may sleep; "
        "watching, UART read-only" % (r.get("granted_tau_s"), t3324,
                                      r.get("granted_src")))
    obs = _sleep_watch(ctx, {"t3324_s": t3324, "t_on": r.get("t_on")})
    v = None
    try:
        v = meter.stats().get("vbus_v")
    except Exception:
        pass
    gc.collect()
    feat = _b_verdict(obs, t3324, hw, v)
    obs["bins"] = None
    gc.collect()
    sl.update(feat)
    for k in ("rel_before_watch", "bins_fallback", "urc_log"):
        if obs.get(k):
            sl[k] = obs[k]
    if obs.get("timer"):
        sl["timer_tau_s"], sl["timer_act_s"] = obs["timer"]
    if obs["why"] != "ok":
        sl["watch_why"] = obs["why"]
    log("B: sleep %s -- E1 %s, E2 %s (%s), E3 %s; idle %s mA, plateau %s mA, "
        "silence %s s, entry %s s (err %s s)"
        % (feat["verdict"], feat["e1_urc"], feat.get("e2"),
           feat.get("e2_mode"), feat.get("e3"), feat.get("i_idle_med_ma"),
           feat.get("i_plato_ma"), feat.get("e3_silence_s"),
           feat.get("t_entry_s"), feat.get("t_entry_err_s")))
    # the backup path: no floor yet, PSM proved by E1 + E3
    if not cal and feat.get("e1_urc") and feat.get("e3") \
            and feat.get("i_plato_ma") is not None:
        store.calib_update(cfg.BOARD_ID, cfg.SENSOR_ID, feat["i_plato_ma"],
                           feat.get("plato_sigma_ma"), "psm_plateau",
                           FW_VER, cfg.CALIB_DRIFT_MA, cfg.CALIB_REPEAT_MA)
        sl["calib_from_psm"] = True
    return _b_wake(ctx, slot, snap, r, feat, ip0)


def _b_verdict(obs, t3324, hw, v):
    """sleepdet.analyze over the bins of the watch (+ the spikes of a "none"
    verdict and the paging period of the idle reference); a MemoryError
    gives the verdict "unclear" and the wake goes on. Releases the bins."""
    try:
        feat = sleepdet.analyze(obs["bins"], {"t_rel_s": obs["t_rel_s"],
                                              "t3324_s": t3324,
                                              "e1_t_s": obs["e1_t_s"]},
                                hw_floor_ma=hw,
                                lsb_ma=sleepdet.SENSOR_LSB_MA.get(
                                    cfg.SENSOR_ID, 0.1),
                                v_bus=v, tick=tick)
        if feat.get("verdict") == "none":
            sp = _spikes(obs["bins"], feat, t3324)
            if sp is not None:
                feat["spikes_s"] = sp
        tr = feat.get("t_rel_s")
        if tr is not None and t3324:
            # the paging period of the idle reference -- drx_period_s
            # varied 1.6-5 s for a 2.56 s network
            ip = sleepdet.idle_period(obs["bins"],
                                      tr + sleepdet.REF_SETTLE_S,
                                      tr + t3324 - sleepdet.REF_MARGIN_S)
            if ip:
                feat["idle_period_s"] = ip["period_s"]
    except MemoryError:
        # no verdict, but the wake and the snapshot go on
        log("B: !! MemoryError in the sleep analysis -- verdict unclear")
        feat = {"verdict": "unclear", "why": "mem",
                "e1_urc": obs["e1_t_s"] is not None,
                "e1_t_s": obs["e1_t_s"], "t_rel_s": obs["t_rel_s"],
                "t3324_s": t3324, "observe_s": obs["observe_s"],
                "hw_floor_ma": hw}
    finally:
        obs["bins"].release()                           # the pool back
    return feat


def _b_wake(ctx, slot, snap, r, feat, ip0):
    """After the verdict: a module that never slept is closed and the
    snapshot goes at the end (False); else PWRKEY (revive if it does not
    answer), the same registration?, PDP, and the snapshot right after the
    wake (True)."""
    modem, meter, tx = ctx["modem"], ctx["meter"], ctx["tx"]
    sl = snap["sleep"]
    # --- wake -------------------------------------------------------------
    asleep = feat["verdict"] in ("confirmed", "current_only", "urc_only")
    if not asleep and modem.at_ready(tries=2):
        # it never slept: close the point, the snapshot goes at the end
        sl["wake_by"] = "none"
        if feat.get("verdict") == "none":
            sl["diag_none"] = _diag_none(modem)
            if getattr(cfg, "DIAG_NONE_EXT", True):
                sl["diag2"] = _diag2(modem)
        r2 = modem.psm_point_close(r)
        _psm_fields(snap, r2)
        return False
    e_w0, t_w0 = meter.e_mj, time.ticks_ms()
    modem.reg_lost_at = None
    w = modem.psm_wake()
    reset = False
    if w.get("ok"):
        sl["wake_by"] = w.get("how", "pwrkey")   # board 2A: "powercycle"
        sl["t_wake_answer_s"] = w.get("t_wake_answer_s")
        if "pulse_valid" in w:
            sl["pulse_valid"] = bool(w["pulse_valid"])
    else:
        rv = modem.revive("psm_wake")
        sl["wake_by"] = "revive" if rv.get("ok") else "failed"
        reset = rv.get("level") == 3
        if rv.get("ok"):
            sl["t_wake_answer_s"] = round(
                time.ticks_diff(time.ticks_ms(), t_w0) / 1000.0, 1)
            if getattr(modem, "_ca", None):
                modem.tls_setup(modem._ca)
    if sl["wake_by"] == "failed":
        log("B: !! the module did not wake -- restore and send at the end")
        return False
    # --- the same registration? -------------------------------------------
    if modem.wait_registered(30) is not None:
        sl["t_reg_after_wake_s"] = round(
            time.ticks_diff(time.ticks_ms(), t_w0) / 1000.0, 1)
    ip1 = modem.pdp_ip()
    if ip0 and ip1:
        sl["ip_same"] = ip0 == ip1
    lost = modem.reg_lost_at is not None and \
        time.ticks_diff(modem.reg_lost_at, t_w0) >= 0
    # a PWRKEY wake brings a NEW PDN on BG95 (pitfall 150) -- a new IP even
    # after a real PSM; ip_same stays a field only
    sl["reattach"] = bool(lost or reset)
    if not modem.pdp_active():
        modem.activate_pdp()
    sl["e_wake_mj"] = round(meter.e_mj - e_w0, 1)
    log("B: awake (%s) in %s s, registered after %s s, ip_same %s, reattach "
        "%s" % (sl["wake_by"], sl.get("t_wake_answer_s"),
                sl.get("t_reg_after_wake_s"), sl.get("ip_same"),
                sl["reattach"]))
    # --- the MO message: the snapshot right after the wake ----------------
    _b_label_end(modem, slot, snap)
    snap["pwr"] = meter.stats()
    ok, _ = tx.send(snap, "B")
    ctx["b_carry"] = {"e_wake_send_mj": round(meter.e_mj - e_w0, 1),
                      "t_wake_send_s": round(time.ticks_diff(
                          time.ticks_ms(), t_w0) / 1000.0, 1),
                      "wake_send_ok": bool(ok)}
    log("B: snapshot %s after the wake: %s mJ in %s s (wake -> PUBACK)"
        % ("sent" if ok else "stored to pending",
           ctx["b_carry"]["e_wake_send_mj"],
           ctx["b_carry"]["t_wake_send_s"]))
    return True


def edrx_sleep_b(ctx, slot, r):
    """eDRX sleep behind EDRX_SLEEP_TEST: QSCLK=1 (UART deaf, pitfall 94),
    a passive watch of 3 granted cycles + 30 s, RESET_N out (pitfall 122;
    the new attach is the known price). At most once per
    EDRX_SLEEP_PERIOD_S per combo, only with eDRX granted. None = not run."""
    if not cfg.EDRX_SLEEP_TEST:
        return None
    g = r.get("granted_edrx_s")
    if not g or r.get("edrx_act_type") == 0 or r.get("why") != "ok":
        return None
    key = "%s/%s" % (slot.get("plmn"), slot.get("rat"))
    a = store.edrx_sleep_age_s(key)
    if a is not None and a < cfg.EDRX_SLEEP_PERIOD_S:
        return None
    modem = ctx["modem"]
    if not modem._pulse_ok("reset"):
        return {"edrx_verdict": "not_tried", "why": "pulse_budget"}
    watch_s = int(min(EDRX_WATCH_MAX_S, max(180, 3 * g + 30)))
    store.edrx_sleep_mark(key)
    log("B: eDRX sleep test -- QSCLK=1, %d s watch, RESET_N out" % watch_s)
    store.arm("edrx:B:sleep")
    try:
        q = modem.qsclk_on()
        obs = _sleep_watch(ctx, {"fixed_s": watch_s})
        cal = store.calib_get(cfg.BOARD_ID, cfg.SENSOR_ID)
        gc.collect()
        try:
            out = sleepdet.analyze_edrx(obs["bins"], {
                "edrx_s": g, "ptw_s": r.get("granted_ptw_s")},
                hw_floor_ma=cal.get("hw_floor_ma"), tick=tick)
        finally:
            obs["bins"].release()            # the pool back
        obs = None
        gc.collect()
        w = modem.reset_wake()
        if w.get("ok"):
            out["wake_by"] = "reset"
            out["t_wake_answer_s"] = w.get("t_wake_answer_s")
        else:
            rv = modem.revive("edrx_sleep")
            out["wake_by"] = "revive" if rv.get("ok") else "failed"
    finally:
        store.disarm()
    out.update({"qsclk_ok": bool(q), "watch_s": watch_s, "reattach": True,
                "granted_edrx_s": g, "sensor": cfg.SENSOR_ID})
    log("B: eDRX sleep %s: %s bursts, period %s s (granted %s s)"
        % (out.get("edrx_verdict"), out.get("edrx_bursts"),
           out.get("edrx_period_s"), g))
    return out
