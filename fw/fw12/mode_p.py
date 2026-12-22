# mode_p.py -- mode P: the full profile of one combo (mode C inside).
# Role: a clean registration without PSM / eDRX (connection metrics, the
#   network block), the inactivity timer INACT_SAMPLES x (median), one TLS
#   handshake, then mode C (PSM and eDRX ranges), the profile message and
#   the profile cache (store.probed_*): "complete", its kind (full /
#   no_psm_edrx) and the age the next P is planned by. 12.2: the RAI probe
#   after C (rai.py, R1) in the P batch; tau_min_s / psm_ng of C into
#   probed.json for the PSM cycle (R2).
# Does not: send before C is done (one batch), overwrite the label at the
#   end (only compares it, pitfall 76), change network or RAT.
# Public: profile_p(ctx, slot) -> {"ok", "plmn", "rat", "c_ran",
#   "c_interrupted"} (+ "why").
# Called by: rotation.run_mode (P).
import config as cfg
import rai
import store
from inact import inact_measure, inact_primary, inact_stats
from mode_b import PROBE_REG_TIMEOUT_S
from mode_c import ranges_c
from mode_g import gnss_block
from report import DEVICE_ID, USERNAME, base_msg, fail_msg, label_msg
from secrets import HUB, SAS_TOKEN
from util import log

# ---- mode P: profile -------------------------------------------------------
# One sample cannot reveal an outlier (once 56.3 s instead of 20 s).
INACT_SAMPLES = 5
QCSQ_TRIES = 3


# =========================================================================
#  MODE P -- full profile of one combo (mode C inside)
# =========================================================================
def profile_p(ctx, slot):
    """Profile of the current combo. Order: registration + PDP ->
    inactivity N x -> mode C -> summary."""
    modem, meter, tx = ctx["modem"], ctx["meter"], ctx["tx"]
    log("P: network profile start (%s/%s)" % (slot["plmn"], slot["rat"]))
    # "tried" at the START -- a crash inside P (WDT, exception) must not
    # start P again at once (C once ran 3x in 6 h on 23001/nbiot); retry
    # after PROFILE_RETRY_S, BLE "p" bypasses it. Overwritten at the end.
    store.probed_add(slot["plmn"], slot["rat"], ok=False, why="started")
    meter.reset()
    prof = base_msg(slot, "network_profile")

    # --- 1) clean registration without PSM/eDRX -> connection metrics ----
    modem.psm_disable()
    modem.edrx_disable()
    modem.cfun_cycle()
    det = modem.wait_reg_urc(PROBE_REG_TIMEOUT_S)
    if det["t"] is None:
        log("P: registration on %s/%s failed -- no profile"
            % (slot["plmn"], slot["rat"]))
        store.probed_add(slot["plmn"], slot["rat"], ok=False)
        slot["reg_fail"] += 1
        modem.cfun_cycle()
        modem.wait_reg()
        modem.activate_pdp()
        tx.send(fail_msg("P", slot, "no_reg"), "P")
        return {"ok": False, "why": "no_reg"}
    pdp_ok = modem.activate_pdp()
    net = label_msg(modem, slot, prof)
    plmn = prof["plmn"]
    # the network the profile REALLY started on (after its own registration)
    plmn_p0 = modem.registered_plmn() or plmn
    prof["rat_expected_table"] = ",".join(cfg.plmn_rats(plmn))
    # age of the previous profile against the REAL network (pitfall 41)
    prev_age = store.probed_age_s(plmn, prof["rat"])
    if prev_age is not None:
        prof["age_s"] = prev_age
    prof["conn"] = {"pdp_ok": pdp_ok}
    if det.get("t_register_s") is not None:
        prof["conn"]["t_register_s"] = det["t_register_s"]
    g = gnss_block()
    if g:
        prof["gnss"] = g
    prof["net"] = dict([(k, net[k]) for k in
                        ("tech", "band", "earfcn", "rsrp", "rsrq", "rssi",
                         "sinr_raw", "celevel", "tac", "cellid") if k in net])

    # --- 2) inactivity timer several times -> median ---------------------
    _p_inact(modem, prof, plmn_p0)

    # --- 3) mode C -- PSM and eDRX ranges ---------------------------------
    # the profile carries THE SAME blocks as range_summary; ACT_LOW sizes
    # its watch by the inactivity of THIS run
    ctx["inact_s"] = prof["inact"].get("median_s")
    # the last profile found no PSM and no eDRX -> C confirms it with 2
    # points instead of the ladders (a "quiet floor" was seen on such a net)
    pe = store.probed().get("%s/%s" % (plmn, prof["rat"])) or {}
    ctx["c_short"] = pe.get("kind") == "no_psm_edrx"
    try:
        c = ranges_c(ctx, slot)
    finally:
        ctx.pop("inact_s", None)
        ctx.pop("c_short", None)
    summ = c.get("summary") or {}
    for blk in ("psm", "edrx", "gates"):
        if summ.get(blk):
            prof[blk] = dict(summ[blk])
    if c.get("plmn_changed"):
        prof["plmn_changed"] = True

    # --- 3b) RAI (12.2 R1, RAI_TEST): once per combo and campaign ----------
    extra = []
    try:
        r = rai.probe(ctx, slot)
        if r:
            extra.append(r)
    except Exception as e:
        log("P: RAI probe failed: %r" % (e,))

    # --- 4) summary --------------------------------------------------------
    return _p_send(ctx, slot, prof, c, plmn_p0, extra)


def _p_inact(modem, prof, plmn_p0):
    """Step 2: the inactivity timer INACT_SAMPLES x -> median; the signal
    when the registration had none; did the network change meanwhile?;
    the connection metrics (one extra TLS handshake when the method is
    not MQTT)."""
    prim = inact_primary()
    vals, evs, conn = [], [], {}
    for i in range(INACT_SAMPLES):
        t, ev, why = inact_measure(modem, prim, conn)
        if t is None:
            log("P: sample %d/%d -- %s" % (i + 1, INACT_SAMPLES, why))
            continue
        vals.append(round(t, 2))
        evs.append(ev)
        log("P: inactivity %d/%d = %.2f s (rrc_events=%d)"
            % (i + 1, INACT_SAMPLES, t, ev))
    prof["inact"] = inact_stats(vals, evs)
    prof["inact"]["trigger"] = prim     # no delta against an expected value
    # the radio is measured by now -- the QCSQ right after the registration
    # used to say -44 dBm on Cat-M
    if prof["net"].get("rsrp") is None:
        q = modem.qcsq_read(QCSQ_TRIES)
        if q.get("rsrp") is not None:
            prof["net"].update(q)
        else:
            prof["net"]["why"] = "no_valid_qcsq"
    # check IN THE MIDDLE: the network may switch during minutes of samples
    _p = modem.registered_plmn()
    if _p and plmn_p0 and _p != plmn_p0:
        log("P: !! FINDING: network changed during inactivity %s -> %s"
            % (plmn_p0, _p))
        prof["plmn_changed"] = True
        prof["plmn_after"] = _p
    if conn:
        prof["conn"].update(conn)
    elif prim != "mqtt":
        # one extra connection for the TLS handshake time
        c0 = modem.mqtt_connect(HUB, DEVICE_ID, USERNAME, SAS_TOKEN)
        if c0:
            prof["conn"].update(c0)
            modem.mqtt_close()


def _p_send(ctx, slot, prof, c, plmn_p0, extra=()):
    """Step 4: the label check at the end, the energy, "complete" and its
    kind, the profile through the queue, the profile cache. Returns the
    result of profile_p."""
    modem, meter, tx = ctx["modem"], ctx["meter"], ctx["tx"]
    # the label is NOT overwritten at the end (pitfall 76)
    plmn_end = modem.registered_plmn()
    if plmn_p0 and plmn_end and plmn_end != plmn_p0:
        log("P: !! FINDING: profile started on %s and ends on %s -- label "
            "stays %s" % (plmn_p0, plmn_end, prof.get("plmn")))
        prof["plmn_changed"] = True
        prof["plmn_after"] = plmn_end
    if prof.get("plmn_changed"):
        prof["plmn_start"] = plmn_p0
    prof["pwr"] = meter.stats()
    log("P: profile cost %.0f mJ in %.0f s"
        % (prof["pwr"]["e_mj"], prof["pwr"]["win_s"]))
    # "complete" with an inactivity median AND the PSM and eDRX answers --
    # "no PSM, no eDRX" is an answer too (23001/catm used to run P+C every
    # day with the same result)
    ranges = [k for b in ("psm", "edrx") for k in prof.get(b, {})
              if k.endswith("_s")]
    neg = (prof.get("psm") or {}).get("why") == "not_granted" and \
        (prof.get("edrx") or {}).get("why") == "not_used"
    good = (prof["inact"].get("median_s") is not None
            and (bool(ranges) or neg) and not prof.get("plmn_changed")
            and not c.get("short_changed"))
    prof["profile_ok"] = good
    kind = "no_psm_edrx" if neg and not ranges else "full"
    if good:
        prof["profile_kind"] = kind
    # through the queue first like the C batch -- a crash in the send
    # delays the profile, it does not lose it
    msgs = [prof] + list(extra)          # 12.2: rai_probe in the batch
    ok = tx.send_batch(msgs, "P", plmn=prof.get("plmn")) == len(msgs)
    log("P: profile %s (%s/%s, complete=%s)"
        % ("sent" if ok else "stored to pending", prof["plmn"],
           prof["rat"], good))
    # on a drift ok=False goes to the cache for BOTH networks
    if prof.get("plmn_changed"):
        for _pl in (plmn_p0, prof.get("plmn_after"), prof.get("plmn")):
            if _pl and _pl != "unknown":
                store.probed_add(_pl, prof["rat"], ok=False)
        return {"ok": False, "why": "plmn_changed",
                "plmn": prof["plmn"], "rat": prof["rat"], "c_ran": True,
                "c_interrupted": c.get("interrupted")}
    psm = prof.get("psm") or {}
    extra = {}
    if getattr(cfg, "PSM_CYCLE", True) and c.get("summary"):  # R2 reads
        if psm.get("tau_min_s"):
            extra["tau_min_s"] = psm["tau_min_s"]
        elif psm.get("why") == "not_granted" or \
                psm.get("tau_min_mode") == "rejected":
            extra["psm_ng"] = True
    store.probed_add(prof["plmn"], prof["rat"], ok=good,
                     kind=kind if good else None, **extra)
    # an interrupted C inside P runs again in the next slot (rotation)
    return {"ok": good, "plmn": prof["plmn"], "rat": prof["rat"],
            "c_ran": True, "c_interrupted": c.get("interrupted")}
