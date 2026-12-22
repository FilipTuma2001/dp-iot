# mode_t.py -- mode T (12.2 R2): one whole PSM cycle, the module woken by
#   its own periodic TAU (T3412) -- the only regular way out of PSM on
#   board 2A and the cost of a TAU for the battery estimate.
# Role: once per combo and campaign (PSM_CYCLE, after P and B, >= 2 good
#   A; the combos of a country in the order of their T3412, shortest
#   first -- _turn(), the rotation itself unchanged): ask for the shortest
#   T3412 the network gave in C (probed.json
#   tau_min_s, written by P) and Active 60 s; the entry (PSM POWER DOWN);
#   the floor; then the MCU only READS the UART and the current until the
#   module wakes by itself (+QCSCON: 1,1 / +CEREG / +QPSMTIMER / RDY, or
#   the current over the floor); the URCs of the TAU with their times
#   until the RRC release (= its energy); in Active (the module proved
#   awake) the IP, CPSMS=0 read back and a new registration. Over its
#   budget (PSM_CYCLE_MAX_S per combo, PSM_CYCLE_DAY_S per country) the
#   fuse wakes it (kit PWRKEY, 2A the modem branch: modem.psm_wake) ->
#   wake_by "forced". Always restored in finally (pitfall 142).
# Does not: decide when (plan / rotation.due_modes), switch networks or
#   send telemetry during the cycle (the hole in the data is its price).
# Public: due(slot, b_due), psm_cycle(ctx, slot); ENTRY_MAX_S.
# Called by: rotation (due_modes, run_mode).
import time

import config as cfg
import store
import timers
import util
from mode_b import PROBE_REG_TIMEOUT_S, _sleep_bailout
from report import base_msg
from sleepdet import sensor_ma
from util import age_s, log, now_epoch

ACT_S = 60                    # the Active asked for
ENTRY_MAX_S = 300             # PSM POWER DOWN within this after Active
FLOOR_S = 20                  # the floor: the mean of this long asleep
WAKE_MARGIN_S = 600           # T3412 + this, then the fuse
TAU_TAIL_S = 30               # the TAU's RRC release awaited this long
URC_N = 12                    # URCs kept in the message
WAKE_URC = ("+QCSCON: 1,1", "+CEREG:", "+QPSMTIMER:", "RDY", "APP RDY")
MAX_S = 16200                 # PSM_CYCLE_MAX_S default (4.5 h per combo)
DAY_S = 86400                 # PSM_CYCLE_DAY_S default (24 h per country)
ORDER_WAIT_S = 86400          # PSM_ORDER_WAIT_S default: _turn waits <= 1 day
_WAIT = {}                    # combo -> epoch of its first deferral (RAM)


def _day_used(add_s=0):
    """Seconds of PSM cycles today (health.json psm_cycle_day), + add_s."""
    h = store.health()
    d = h.get("psm_cycle_day")
    day = now_epoch() // 86400
    if not isinstance(d, dict) or d.get("d") != day:
        d = {"d": day, "s": 0}
    if add_s:
        d["s"] = int(d.get("s", 0) + add_s)
        h["psm_cycle_day"] = d
        store.health_save()
    return d.get("s", 0)


def due(slot, b_due):
    """PSM_CYCLE on, P and B done in this slot (B when due), >= 2 good A,
    not yet in the campaign on this combo, a T3412 known from C (or its
    "not granted") and room in the day's budget."""
    if not getattr(cfg, "PSM_CYCLE", True) or "T" in slot.get("done", []):
        return False
    if "P" not in slot.get("done", []) and \
            not store.probed_ok(slot.get("plmn"), slot.get("rat")):
        return False
    if b_due and "B" not in slot.get("done", []):
        return False
    if slot.get("a_ok", 0) < 2:
        return False
    e = store.probed().get("%s/%s" % (slot.get("plmn"), slot.get("rat")))
    if not e or not (e.get("tau_min_s") or e.get("psm_ng")):
        return False
    a = age_s(e.get("psm_cycle_t"))
    if a is not None and a < getattr(cfg, "CAMPAIGN_S", 7 * 86400):
        return False
    if e.get("tau_min_s") and not _turn(slot, int(e["tau_min_s"])):
        return False
    return _day_used() + int(e.get("tau_min_s") or 0) <= \
        getattr(cfg, "PSM_CYCLE_DAY_S", DAY_S)


def _turn(slot, tau):
    """Shortest T3412 first, without touching the rotation: T waits on
    this combo while another combo of the country (listed, not rat_absent)
    has no profile yet -- the first round is not over, its T3412 unknown --
    or has a complete profile with a shorter T3412 (equal: the smaller key)
    and its cycle still pending in the campaign. A combo without PSM or
    with a failed profile never blocks. No combo waits longer than
    PSM_ORDER_WAIT_S: a blocker that never gets to T (no 2 good A, the
    node held on one combo) must not starve the others."""
    me = "%s/%s" % (slot.get("plmn"), slot.get("rat"))
    pr = store.probed()
    camp = getattr(cfg, "CAMPAIGN_S", 7 * 86400)
    for p, r in cfg.combos(cfg.mcc_of(slot.get("plmn"))):
        k = "%s/%s" % (p, r)
        if k == me or store.rat_absent(p, r):
            continue
        e = pr.get(k)
        if e is None:
            return _waited(me)
        t = e.get("tau_min_s")
        if not t or not e.get("ok"):
            continue
        a = age_s(e.get("psm_cycle_t"))
        if (a is None or a >= camp) and (t < tau or (t == tau and k < me)):
            return _waited(me)
    return True


def _waited(me):
    """True once this combo has waited PSM_ORDER_WAIT_S for its turn.
    RAM only: a reboot starts the wait again; an unsynced clock never
    ends it (a 2021 start would end it at once after the sync)."""
    if not util.epoch_valid():
        return False
    now = now_epoch()
    t0 = _WAIT.setdefault(me, now)
    return now - t0 >= getattr(cfg, "PSM_ORDER_WAIT_S", ORDER_WAIT_S)


def _read(modem, urcs, t0):
    """READ ONLY: the lines waiting now -> urcs [[s since t0, line]]."""
    for ln in modem.urc_lines():
        if len(urcs) < URC_N:
            urcs.append([round(time.ticks_diff(time.ticks_ms(), t0)
                               / 1000.0, 1), ln[:60]])
    return urcs


def _wait(modem, until_s, cond, urcs, t0):
    """Read only, tick() between, until cond() or until_s. -> True / False."""
    end = time.ticks_add(time.ticks_ms(), int(until_s * 1000))
    while time.ticks_diff(end, time.ticks_ms()) > 0:
        _read(modem, urcs, t0)
        if cond():
            return True
        time.sleep_ms(100)
        util.tick()
    return False


def _woke(modem, urcs, n0, meter, floor_ma):
    """The module is awake by itself: a wake URC since index n0, or the
    current PSM_DROP over the floor (a TAU draws tens of mA)."""
    for _t, ln in urcs[n0:]:
        for u in WAKE_URC:
            if ln.startswith(u):
                return True
    if floor_ma is None or meter is None:
        return False
    try:
        i = meter.sample() * 1000.0
    except Exception:
        return False
    return i - floor_ma >= sensor_ma("psm_drop")


def _asleep(ctx, m, tau, g_act):
    """From the registration: the entry, the floor, the wake by T3412 or
    the fuse. Fills m; returns "t3412" / "forced" / "no_entry"."""
    modem, meter = ctx["modem"], ctx["meter"]
    urcs = m["urcs"]
    t_reg = time.ticks_ms()
    modem.psm_down_at = None
    if not _wait(modem, ENTRY_MAX_S + (g_act or ACT_S),
                 lambda: modem.psm_down_at is not None, urcs, t_reg):
        return "no_entry"
    t_ent = time.ticks_ms()
    m["t_entry_s"] = round(time.ticks_diff(t_ent, t_reg) / 1000.0, 1)
    meter.reset()
    _wait(modem, FLOOR_S, lambda: False, urcs, t_reg)
    st = meter.stats()
    floor = st.get("i_avg_ma")
    m["floor_ma"] = floor
    n0 = len(urcs)
    lim = min(tau + WAKE_MARGIN_S,
              getattr(cfg, "PSM_CYCLE_MAX_S", MAX_S)) - FLOOR_S
    woke = _wait(modem, max(0, lim),
                 lambda: _woke(modem, urcs, n0, meter, floor), urcs, t_reg)
    t_w = time.ticks_ms()
    m["t_asleep_s"] = round(time.ticks_diff(t_w, t_ent) / 1000.0, 1)
    if not woke:
        log("T: no wake by T3412 within the budget -> the fuse")
        w = modem.psm_wake()
        m["fuse_ok"] = bool(w.get("ok"))
        return "forced"
    m["dev_s"] = round(m["t_asleep_s"] - tau, 1)
    e_w = meter.e_mj
    modem.rrc_rel_at = None
    _wait(modem, TAU_TAIL_S, lambda: modem.rrc_rel_at is not None, urcs,
          t_reg)
    m["e_tau_mj"] = round(meter.e_mj - e_w, 1)
    m["t_tau_s"] = round(time.ticks_diff(time.ticks_ms(), t_w) / 1000.0, 1)
    cer = [ln for _t, ln in urcs[n0:] if ln.startswith("+CEREG:")]
    m["tau_kind"] = "attach" if any(c.split(":")[1].strip()[:1] in "02"
                                    for c in cer) else "tau"
    return "t3412"


def psm_cycle(ctx, slot):
    """Mode T. -> {"ok", "why"}; the psm_cycle message is sent here."""
    modem, meter, tx = ctx["modem"], ctx["meter"], ctx["tx"]
    plmn, rat = slot.get("plmn"), slot.get("rat")
    e = store.probed().get("%s/%s" % (plmn, rat)) or {}
    t_w = _WAIT.pop("%s/%s" % (plmn, rat), None)
    if t_w is not None:
        log("T: %s/%s waited %d s for its turn (shorter T3412 first)"
            % (plmn, rat, now_epoch() - t_w))
    store.probed_add(plmn, rat, ok=store.probed_ok(plmn, rat),
                     psm_cycle_t=now_epoch())     # tried: never a loop
    m = base_msg(slot, "psm_cycle")
    m["plmn"], m["rat"], m["urcs"] = plmn, rat, []
    if e.get("psm_ng") or not e.get("tau_min_s"):
        m["psm_cycle"] = "not_granted"
        tx.send(m, "T")
        return {"ok": True, "why": "not_granted"}
    tau = int(e["tau_min_s"])
    t0, e0 = time.ticks_ms(), meter.e_mj
    m["req_tau_s"], m["req_act_s"] = tau, ACT_S
    ip0 = modem.pdp_ip()
    why = "no_grant"
    flow = False                         # the steps ran without exception
    store.arm("psm_cycle")
    try:
        modem.edrx_disable()                 # PSM XOR eDRX (C)
        modem.psm_request_bits(timers.enc_exact(tau, timers.T3412_UNITS)
                               or timers.enc_timer(tau, timers.T3412_UNITS),
                               timers.enc_timer(ACT_S, timers.T3324_UNITS))
        modem.cfun_cycle()
        det = modem.wait_reg_urc(PROBE_REG_TIMEOUT_S)
        g = dict(det.get("granted") or {})
        if g.get("granted_act_s") is None and det.get("t") is not None:
            q = modem.psm_network()          # CEREG blind: AT+QPSMS?
            if q.get("nw_act_s") is not None:
                g = {"granted_tau_s": q.get("nw_tau_s"),
                     "granted_act_s": q.get("nw_act_s")}
                m["granted_src"] = "qpsms"
        m["granted_tau_s"] = g.get("granted_tau_s")
        m["granted_act_s"] = g.get("granted_act_s")
        if det.get("t") is not None and g.get("granted_act_s") is not None:
            why = _asleep(ctx, m, g.get("granted_tau_s") or tau,
                          g.get("granted_act_s"))
        flow = True
    finally:
        _back(ctx, m, why, ip0, flow)
    m["wake_by"] = why if why in ("t3412", "forced") else None
    m["psm_cycle"] = {"t3412": "ok", "no_grant": "not_granted"}.get(why,
                                                                    why)
    m["psm_cycle_s"] = round(time.ticks_diff(time.ticks_ms(), t0) / 1000.0)
    m["e_mj"] = round(meter.e_mj - e0, 1)
    _day_used(m["psm_cycle_s"])
    ctx["psm_cycle_s"] = m["psm_cycle_s"]      # ops of the next telemetry
    log("T: PSM cycle %s on %s/%s: %s s asleep, wake %s, TAU %s mJ (%s)"
        % (m["psm_cycle"], plmn, rat, m.get("t_asleep_s"), m["wake_by"],
           m.get("e_tau_mj"), m.get("tau_kind")))
    tx.send(m, "T")
    return {"ok": why == "t3412", "why": why}


def _back(ctx, m, why, ip0, flow):
    """Back to normal. The steps ran (flow): the module proved awake (a
    wake URC / the fuse answered / it never slept) -> IP, CPSMS=0 read
    back, a new registration (CPSMS=0 applies from the next one, pitfall
    4). An exception: the bail-out of B (wake, CPSMS=0, registration)."""
    modem = ctx["modem"]
    try:
        if flow and modem.at_ready(tries=2):
            ip1 = modem.pdp_ip()
            m["ip_same"] = bool(ip0) and ip0 == ip1
            m["cpsms0"] = modem.psm_disable()
            modem.cfun_cycle()
            modem.wait_reg(PROBE_REG_TIMEOUT_S)
            modem.activate_pdp()
            store.disarm()
            return
    except Exception as e:
        log("T: !! back to normal: %r" % (e,))
    _sleep_bailout(modem)
