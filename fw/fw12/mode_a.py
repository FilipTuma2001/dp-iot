# mode_a.py -- mode A: the telemetry cycle, THE DEFAULT ACTIVITY.
# Role: one telemetry message per cycle -- window energy, BME280, network,
#   GNSS leak check, MQTT connect, pending flush, health / DL once an hour
#   per combo, publish; the radio metrics of THIS cycle (latency, e_tx,
#   data) go into the NEXT message. A failed cycle goes to the pending
#   queue; the 2nd failure in a row on a combo revives the module first.
#   12.2: the energy per phase of the previous cycle (R6, pwr.ph), the
#   serving cell from QENG (R7, net.pci ...), a slot_close of the queue
#   sent only after the PUBACK of the telemetry (R4), ops.win_short (R5).
# Does not: change network or RAT (rotation via modem.enter_state), decide
#   when A is due (plan), keep the queue (tx, store).
# Public: cycle_a(ctx, slot, prev) -> (ok, prev); phases(ctx, meter, prev)
#   (R6, also for rotation.slot_close).
# Called by: app.step() (every INTERVAL_A_S).
import time

import board
import config as cfg
import health
import store
import util
from mode_g import (GNSS_LEAK_MA, GNSS_STATE, a_ref_add, a_ref_ma, gnss_block,
                    gnss_leak_check)
from atparse import qeng_serving
from report import CA_UFS, DEVICE_ID, USERNAME, base_msg, label_msg, sas_days
from secrets import HUB, SAS_TOKEN
from tx import MSG_BUDGET_B, fit_payload, is_close
from util import log, mem_free_gc


MIN_WINDOW_S = 60             # a shorter window is degenerate, not sent
# counters that are 0 in 100 % of the data go only when != 0, all of them
# once an hour (the RPi reads a missing one as 0)
OPS_FULL_S = 3600
SAS_CHECK_S = 24 * 3600       # ops.sas_days once a day
PH_MIN_S = 0.3                # R6: a shorter phase from 10 Hz samples = null
PH_SEQ = (("tls", "conn", "tls"), ("mqtt", "tls", "mqtt"),
          ("pub", "mqtt", "pub"), ("close", "pub", "end"))


def data_delta(tx0, rx0, tx1, rx1):
    """AT+QGDCNT difference; {} = not measured (a negative one = restart)."""
    if tx0 is None or rx0 is None or tx1 is None or rx1 is None:
        return {}
    dtx, drx = tx1 - tx0, rx1 - rx0
    if dtx < 0 or drx < 0:
        return {}
    return {"tx_b": dtx, "rx_b": drx}


def _log_bb(*a):
    """A line of a failed cycle A into the black box too."""
    util.BB_FORCE[0] += 1
    try:
        log(*a)
    finally:
        util.BB_FORCE[0] -= 1


def _combo_of(slot):
    return "%s/%s" % (slot.get("plmn"), slot.get("rat"))


def _fail_why(ctx, slot, conn, modem):
    """The reason for this message -- the connect of THIS cycle failed
    (conn_why of mqtt_connect), else the last reason of the slot while it
    has failures, else the reason of a series not reported yet."""
    if conn is None:
        why = getattr(modem, "conn_why", None) or "no_mqtt"
        ctx["fail_why"] = slot["fail_why"] = why
        return why
    if slot.get("a_fail", 0) and slot.get("fail_why"):
        return slot["fail_why"]
    return ctx.get("fail_pend")


def _a_failed(ctx, slot):
    """A failed cycle A -- the series on this combo grows."""
    s = ctx.get("afail")
    c = _combo_of(slot)
    if not s or s.get("combo") != c:
        s = ctx["afail"] = {"combo": c, "n": 0, "o2": False}
    s["n"] += 1
    ctx["fail_pend"] = ctx.get("fail_why")


def _a_ok(ctx):
    """A good cycle A: the series is over; its reason went out in this
    message (fail_pend) -- cleared now."""
    ctx.pop("afail", None)
    ctx.pop("fail_pend", None)


def _a_fail_recover(ctx, slot):
    """After the 2nd failed cycle A in a row on the same combo, BEFORE the
    next try: revive("a_fail") (level 0: Esc + AT) and the SSL / MQTT
    settings again -- a series used to last until the rescue an hour
    later, while REVIVE level 0 cured it at once (pitfall 159). At most
    once per series; counted in ops.revives."""
    s = ctx.get("afail")
    if not s or s.get("o2") or s.get("n", 0) < 2 \
            or s.get("combo") != _combo_of(slot):
        return False
    s["o2"] = True
    modem = ctx["modem"]
    _log_bb("A: %d failed cycles in a row on %s (%s) -> REVIVE (a_fail) + "
            "TLS again (O2)" % (s["n"], s["combo"], ctx.get("fail_why")))
    n0 = len(getattr(modem, "revive_log", []) or [])
    try:
        modem.revive("a_fail")
    except Exception as e:
        log("A: revive a_fail: %r" % (e,))
    if len(getattr(modem, "revive_log", []) or []) == n0:
        ctx["revives"] = ctx.get("revives", 0) + 1   # level 0, not reported
    try:
        modem.tls_setup(getattr(modem, "_ca", None) or CA_UFS)
    except Exception as e:
        log("A: tls_setup after a_fail: %r" % (e,))
    return True


def _ph(meter, e, dt_ms):
    s = dt_ms / 1000.0
    if s < PH_MIN_S and not getattr(meter, "exact", False):
        return None                     # 10 Hz samples: > 30 % uncertain
    return [round(e, 1), round(s, 2)]


def phases(ctx, meter, prev):
    """R6: the phases of the PREVIOUS cycle A from the marks of this
    window (it began at that cycle's reset): tls (connect -> QMTOPEN), mqtt
    (-> QMTCONN), pub (-> PUBACK, the queue flushed before the telemetry
    included), close (PUBACK -> MQTT closed, without health / DL), tail
    (closed -> +QCSCON: 1,0 -- the radio, not the MQTT disconnect), idle
    (the release -> now); reg after a switch. {name: [mJ, s] or None};
    tls + mqtt + pub + close = e_tx. None without the marks."""
    out = {}
    reg = ctx.pop("ph_reg", None)
    if reg:
        out["reg"] = reg
    m = getattr(meter, "marks", None)
    if not m or "conn" not in m or "end" not in m:
        return out or None
    hold = prev.get("ph_hold") or (0.0, 0)
    for name, a, b in PH_SEQ:
        if a in m and b in m:
            e = m[b][0] - m[a][0]
            dt = time.ticks_diff(m[b][1], m[a][1])
            if name == "close":
                e, dt = e - hold[0], dt - hold[1]
            out[name] = _ph(meter, e, dt)
    a = m["end"]
    rel = m.get("rel")
    if rel is not None and time.ticks_diff(rel[1], a[1]) >= 0:
        out["tail"] = _ph(meter, rel[0] - a[0], time.ticks_diff(rel[1], a[1]))
        a = rel
    out["idle"] = _ph(meter, meter.e_mj - a[0],
                      time.ticks_diff(time.ticks_ms(), a[1]))
    return out


def _arm(modem, meter):
    """R6 on: the meter books the phase marks of this cycle A."""
    on = getattr(cfg, "PHASES", True)
    meter.marks = {} if on else None
    modem.on_phase = meter.mark if on else None


def _qeng_net(modem, net):
    """R7: AT+QENG="servingcell" (QuecCell AN 2.3) next to QNWINFO /
    QCSQ: net.state, pci, srxlev, bw_dl and its RSRP / SINR (q_rsrp,
    q_sinr) for the comparison with QCSQ. LIMSRV while CEREG says 1 / 5 =
    camped without service -> no label (label_why limsrv, pitfall 76)."""
    q = qeng_serving(modem.at('AT+QENG="servingcell"', wait=1.0,
                              expect=None))
    if not q:
        return
    net["state"] = q["state"]
    for k, n in (("pci", "pci"), ("srxlev", "srxlev"), ("bw_dl", "bw_dl"),
                 ("rsrp", "q_rsrp"), ("sinr", "q_sinr")):
        if q.get(k) is not None:
            net[n] = q[k]
    if q["state"] == "LIMSRV" and net.get("reg") in (1, 5) \
            and not net.get("label_why"):
        net["label_why"] = "limsrv"
        net.pop("oper", None)


def _window_flags(ctx, msg, pwr):
    """The cost of B's "wake -> send" (PWRKEY -> PUBACK of the snapshot)
    -- a message cannot carry its own cost, like pwr.e_tx_mj -- and a
    window GNSS touched (FLAGGED, excluded from energy)."""
    carry = ctx.pop("b_carry", None)
    if carry:
        pwr.update(carry)
    if GNSS_STATE["in_window"]:
        msg["gnss_in_window"] = True
        pwr["gnss_mj"] = round(GNSS_STATE["e_mj"], 1)
        GNSS_STATE["in_window"] = False
        GNSS_STATE["e_mj"] = 0.0


def cycle_a(ctx, slot, prev):
    """Returns (ok, prev); ok=None for a skipped cycle.

    prev carries this cycle's radio metrics into the NEXT message (a
    message cannot contain its own latency, energy or data volume).
    seq is assigned only here, after the window check: a skipped cycle
    uses no number. Order: measure() -> connect, DL start, flush ->
    the message (ops_block) -> send()."""
    modem, meter, tx = ctx["modem"], ctx["meter"], ctx["tx"]
    pwr = meter.stats()
    if pwr["win_s"] < MIN_WINDOW_S:
        # ok=None = NOTHING LEARNED: must neither raise nor reset counters
        log("A: window %.1f s -- cycle skipped" % pwr["win_s"])
        meter.reset()
        return None, {}
    ph = phases(ctx, meter, prev) if getattr(cfg, "PHASES", True) else None
    meter.reset()
    _arm(modem, meter)
    ctx["seq"] += 1
    store.seq_save(ctx["seq"])          # reserve BEFORE sending (gap > dup)
    t, p, h, net, leak, combo, ia, sus = measure(ctx, slot, pwr)
    # the RRC state right before the TX, the release after the previous
    # one (booked by every read, ble_cmd.service_urc in the idle loop)
    rrc_pre = modem.rrc_state()
    rel, t_end = modem.rrc_rel_at, prev.get("t_tx_end")

    pwr.update(prev.get("tx", {}))
    if ph:
        pwr["ph"] = ph
    meter.mark("conn")
    e_tx0, t_tx0 = meter.e_mj, time.ticks_ms()
    d_tx0, d_rx0 = modem.data_counter()
    conn = modem.mqtt_connect(HUB, DEVICE_ID, USERNAME, SAS_TOKEN)
    # health / DL once an hour per combo, right after the PUBACK (hold)
    hz = conn is not None and health.due(combo)
    dl = None
    if hz:
        try:
            dl = health.dl_start(modem, ctx["seq"], DEVICE_ID)
        except Exception as e:          # never the telemetry for it
            log("A: DL start failed: %r" % (e,))
    pend = store.pending_count()
    flushed = 0
    if conn:                            # slot_close stays (R4, keep_close)
        flushed = tx.flush()
    c = _conn_fields(conn, prev, rrc_pre, rel, t_end)
    health.t_rel_note(combo, c.get("t_rel_s"))      # R3

    msg = base_msg(slot, "telemetry")
    msg["seq"] = ctx["seq"]
    msg["env"] = {"t_c": round(t, 2), "p_hpa": round(p, 2),
                  "rh_pct": round(h, 1)}
    msg["pwr"] = pwr
    bat = board.battery()               # board 2A only (B6), None on the kit
    if bat:
        msg["bat"] = bat
    msg["net"] = net
    ops_block(ctx, slot, msg, conn, pend, flushed)
    label_msg(modem, slot, msg, net)
    if not net.get("rat"):
        net["rat"] = slot["rat"]        # without coverage QNWINFO is silent
    if c:
        msg["conn"] = c
    if prev.get("data"):
        msg["data"] = prev["data"]
    for k in ("health", "dl"):          # health / DL of the previous cycle
        if prev.get(k):
            msg[k] = prev[k]
    if dl and dl.get("sub_ok"):
        msg["dl_req"] = {"id": ctx["seq"], "n": health.DL_N}
        health.idle_req(dl, msg["dl_req"], c.get("t_rel_s"), combo)
    g = gnss_block(net, combo, modem)
    if g:
        msg["gnss"] = g
    # sliding mean of the A windows = the awake reference of revive()
    # (not from a window that looked like a GNSS leak)
    if ia is not None and not GNSS_STATE["in_window"] and not leak \
            and not sus:
        r0 = getattr(modem, "i_ref_ma", None)
        modem.i_ref_ma = round(ia if r0 is None else 0.7 * r0 + 0.3 * ia, 2)
        a_ref_add(combo, ia)
    # a pulse was refused by its budget since the last telemetry
    if getattr(modem, "rate_limited", False):
        msg["ops"]["revive_stop"] = "rate_limited"
        modem.rate_limited = False
    _window_flags(ctx, msg, pwr)
    if getattr(cfg, "PHYS_LIMITS", True):
        _phys_limits(msg)
    payload = fit_payload(msg)          # the first one carries a black box
    return send(ctx, slot, msg, payload, conn, hz, dl, combo, flushed,
                (e_tx0, t_tx0, d_tx0, d_rx0))


def _phys_limits(msg):
    """A value outside its physical limit is a measuring error, not a
    property of the network (CLAUDE.md rule 9): a DL wait of seconds cannot
    cost 0 mJ (a window without a sample), a release later than half the
    cycle was booked by a later read. Not sent; its name in ops.bad."""
    bad = []
    dl = msg.get("dl")
    if isinstance(dl, dict) and dl.get("e_mj") == 0 \
            and (dl.get("t_wait_s") or 0) > 1:
        dl = dict(dl)
        del dl["e_mj"]
        msg["dl"] = dl
        bad.append("dl.e_mj")
    c = msg.get("conn")
    if isinstance(c, dict) and c.get("t_rel_s") is not None \
            and c["t_rel_s"] > cfg.INTERVAL_A_S / 2:
        del c["t_rel_s"]
        bad.append("conn.t_rel_s")
    if bad:
        msg["ops"]["bad"] = bad


def _diag_full():
    """Ping + DNS in diagnose() only within DIAG_FAIL_FULL_S of the last
    good publish (health.json last_ok_publish; without a usable stamp the
    ticks of this run's last good publish). Nothing sent yet = full."""
    t = store.silent_s()
    if t is None:
        ok = store.ok_ticks()
        if ok is None:
            return True
        t = time.ticks_diff(time.ticks_ms(), ok) // 1000
    return t <= getattr(cfg, "DIAG_FAIL_FULL_S", 1800)


def _fail_payload(ctx, msg, why):
    """The message that goes to the queue carries its OWN reason (the
    next one's ops.fail_why stays as it was) and the network state of this
    moment (health.diagnose, its energy outside e_tx). Ping and DNS only in
    the first DIAG_FAIL_FULL_S of an outage (_diag_full) -- later failures
    ask the state only. fail_ctx is cut before any measurement when the
    message would not fit."""
    msg["ops"]["fail_this"] = why
    msg["fail_ctx"] = health.diagnose(ctx["modem"], ctx["meter"], HUB,
                                      full=_diag_full())
    p = fit_payload(msg)
    if len(p) > MSG_BUDGET_B:
        msg["fail_ctx"] = {"cut": True}
        p = fit_payload(msg)
    return p


def measure(ctx, slot, pwr):
    """The modem up to date, the failed-A remedy, late DL messages, the
    BME280, the network, the GNSS engine (must be off outside G) and the
    current of the window against the combo's reference.
    Returns (t, p, h, net, leak, combo, ia, sus)."""
    modem, bme = ctx["modem"], ctx["bme"]
    ar = getattr(modem, "after_rdy", None)
    if ar is not None:
        ar()                            # a module restart since -> init first
    _a_fail_recover(ctx, slot)
    health.drain_late(modem)            # +QMTRECV outside a DL window
    t, p, h = bme.read()
    net = modem.net_info()
    if getattr(cfg, "QENG_A", True):
        _qeng_net(modem, net)
    # the GNSS engine must be off outside G (pitfall 147): it once ran
    # 1.7 h after G (+57 mA); AT+QGPS? costs ~0.1 s
    leak = modem.gnss_state() == 1
    if leak:
        o = modem.gnss_off()
        GNSS_STATE["leaks"] += 1
        log("A: !! GNSS engine ON outside G -> QGPSEND (off %s), leak %d"
            % (o.get("off_ok"), GNSS_STATE["leaks"]))
    combo = "%s/%s" % (net.get("oper") or slot.get("plmn"),
                       net.get("rat") or slot.get("rat"))
    # an A window far above the combo's reference while AT+QGPS? says
    # 0 = the GNSS leak of TMCZ Cat-M -> diagnostics and the remedy
    ia = pwr.get("i_avg_ma")
    sus = False
    if ia is not None and not GNSS_STATE["in_window"] and not leak:
        ref = a_ref_ma(combo, modem)
        if ref is not None and ia - ref > GNSS_LEAK_MA:
            sus = True
            log("A: !! window %.1f mA = reference %.1f + %.1f mA (D9)"
                % (ia, ref, ia - ref))
            gnss_leak_check(ctx, combo, "a")
    return t, p, h, net, leak, combo, ia, sus


def _conn_fields(conn, prev, rrc_pre, rel, t_end):
    """msg.conn: the connect of this cycle, the latency of the previous
    one, the RRC state before the TX and the release time after it."""
    c = {}
    if conn:
        c.update(conn)
    if prev.get("lat_ms") is not None:
        c["lat_ms"] = prev["lat_ms"]
    if rrc_pre:
        c["rrc_pre"] = rrc_pre          # 1 is the finding, 0 the rule
    if rel is not None and t_end is not None \
            and time.ticks_diff(rel, t_end) >= 0:
        c["t_rel_s"] = round(time.ticks_diff(rel, t_end) / 1000.0, 1)
    return c


def ops_block(ctx, slot, msg, conn, pend, flushed):
    """msg.ops: boot, uptime, memory, revives; the counters only when != 0
    and all of them once an hour (OPS_FULL_S); why A failed; the frozen
    build (hourly); the module restart step; the SAS expiry once a day;
    the GNSS leak; the reset reason in the first telemetry."""
    modem = ctx["modem"]
    ops = msg["ops"]
    ops.update({"boot": ctx["boots"], "up_s": time.ticks_ms() // 1000,
                "rescue": ctx.get("rescue", 0),
                "mem_free_gc": mem_free_gc(),
                "mem_max_blk": util.mem_max_blk(),
                "revives": ctx.get("revives", 0),
                "pwrkey_wake": store.pwrkey_wake_ok()})
    now_t = time.ticks_ms()
    full = ctx.get("ops_full") is None or \
        time.ticks_diff(now_t, ctx["ops_full"]) >= OPS_FULL_S * 1000
    if full:
        ctx["ops_full"] = now_t
    for k, v in (("fails", slot.get("a_fail", 0)), ("pending", pend),
                 ("flushed", flushed), ("dropped", store.DROPPED[0]),
                 ("gnss_leak", GNSS_STATE["leaks"]),
                 ("gnss_leak2", GNSS_STATE["leaks2"]),
                 ("mdm_rdy", getattr(modem, "mdm_rdy_n", 0))) + (
                (("tac_flips", GNSS_STATE["tac_flips"]),)
                if getattr(cfg, "RELOC_STRICT", True) else ()):
        if v or full:
            ops[k] = v
    if slot.pop("fast_a", False):
        ops["win_short"] = 1            # R5: a short first window of a slot
    pc = ctx.pop("psm_cycle_s", None)
    if pc is not None:
        ops["psm_cycle_s"] = pc         # R2: the hole before this message
    # why A failed -- in every message of the slot with fails and in the
    # first good one after a series (also across a rotation)
    fw_ = _fail_why(ctx, slot, conn, modem)
    if fw_:
        ops["fail_why"] = fw_
    # the frozen build and what the FS shadows (in the full block)
    if full:
        if getattr(cfg, "OPS_BOARD", True):
            ops["board"] = board.BOARD  # the data of the two boards apart
        fz = ctx.get("fz")
        ops["fz"] = fz["n"] if fz else 0
        if fz and fz.get("shadow"):
            ops["shadow"] = list(fz["shadow"])
        if fz and fz.get("utc"):
            ops["fw_build"] = fz["utc"]
    # the step a module restart hit, in the cycle that saw it
    nr = getattr(modem, "mdm_rdy_n", 0)
    if nr != ctx.get("rdy_seen", 0):
        ctx["rdy_seen"] = nr
        ops["mdm_rdy_at"] = modem.mdm_rdy_at
    # the SAS token expiry, in the first telemetry and once a day
    st_ = ctx.get("sas_t")
    if st_ is None or time.ticks_diff(now_t, st_) >= SAS_CHECK_S * 1000:
        sd = sas_days()
        if sd is not None:
            ops["sas_days"] = sd
            ctx["sas_t"] = now_t
    lk = GNSS_STATE.pop("leak", None)
    if lk:
        for k in ("src", "ma", "ref_ma", "fix", "diag"):
            if lk.get(k) is not None:
                ops["leak_" + k] = lk[k]
    # reset reason, cause and the black box only in the FIRST telemetry
    boot_ops = ctx.pop("boot_ops", None)
    if boot_ops:
        msg["ops"].update(boot_ops)


def send(ctx, slot, msg, payload, conn, hz, dl, combo, flushed, mark):
    """No connection -> the queue (and revive a deaf module); else publish
    with health / DL held right after the PUBACK, the TX statistics
    (mark = energy, time and data counters before the connect).
    Returns (ok, prev of the next cycle)."""
    modem, meter, tx = ctx["modem"], ctx["meter"], ctx["tx"]
    e_tx0, t_tx0, d_tx0, d_rx0 = mark
    diag = getattr(cfg, "DIAG_FAIL", True)
    if conn is None:
        _log_bb("A: MQTT unavailable (%s) -> store&forward"
                % ctx.get("fail_why"))
        _a_failed(ctx, slot)
        if diag:                            # before any revive
            payload = _fail_payload(ctx, msg, ctx.get("fail_why"))
        tx._keep(payload, "A", msg.get("plmn"))
        if not modem.at_ready(tries=2):
            modem.revive("cycle_a")         # deaf, not just no network
        return False, {}

    held = {}
    close_q = bool(getattr(tx, "keep_close", False))

    def hold():
        """Health / DL right after the PUBACK, then the queued slot_close
        (R4); their energy and time stay out of e_tx / t_tx (they are in
        health / dl)."""
        e_h, t_h = meter.e_mj, time.ticks_ms()
        if hz:
            held.update(health.after_pub(ctx, combo, HUB, dl))
        if close_q:
            tx.keep_close = False
            n = tx.flush(keep=lambda ln: not is_close(ln))
            log("A: %d slot_close sent after the PUBACK" % n)
        held["e"] = meter.e_mj - e_h
        held["t"] = time.ticks_diff(time.ticks_ms(), t_h)
    def on_fail(why):
        return _fail_payload(ctx, msg, "pub:%s" % why)
    ok, info = tx.send(payload, "A", conn=conn, flush=False,
                       plmn=msg.get("plmn"),
                       hold=hold if (hz or close_q) else None,
                       on_fail=on_fail if diag else None)
    meter.mark("end")                   # R6 (nothing while disarmed)
    t_tx_end = time.ticks_ms()
    modem.rrc_rel_at = None             # the first release after this TX
    tx_stats = {"e_tx_mj": round(meter.e_mj - e_tx0 - held.get("e", 0), 1),
                "t_tx_s": round((time.ticks_diff(t_tx_end, t_tx0)
                                 - held.get("t", 0)) / 1000, 2)}
    d_tx1, d_rx1 = modem.data_counter()
    data = data_delta(d_tx0, d_rx0, d_tx1, d_rx1)
    if not ok:
        ctx["fail_why"] = slot["fail_why"] = "pub:%s" % (
            getattr(tx, "last_why", None) or "failed")
        _log_bb("A: publish failed (%s) -> pending" % ctx["fail_why"])
        _a_failed(ctx, slot)
        return False, {}
    _a_ok(ctx)
    log("A: seq=%d %s/%s lat=%dms tls=%.1fs tx=%.0fmJ/%.1fs data=%s/%sB "
        "pending=%d" %
        (ctx["seq"], msg["plmn"], msg["rat"], info["lat_ms"],
         info.get("t_tls_s", -1), tx_stats["e_tx_mj"], tx_stats["t_tx_s"],
         data.get("tx_b", "-"), data.get("rx_b", "-"), flushed))
    nxt = {"lat_ms": info["lat_ms"], "tx": tx_stats, "data": data,
           "t_tx_end": t_tx_end, "label": (msg.get("plmn"), msg.get("rat")),
           "ph_hold": (held.get("e", 0.0), held.get("t", 0))}
    if held.get("health"):
        nxt["health"] = held["health"]
    if held.get("dl") is not None:
        nxt["dl"] = held["dl"]
    return True, nxt
