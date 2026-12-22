# rai.py -- 12.2 R1: does the network honour RAI (Release Assistance)?
# Role: one probe per combo and campaign inside P (after C): a UDP socket
#   (AT+QIOPEN, TCP/IP AN V1.1 2.3.4) to RAI_TARGET (default: the DNS
#   server of the PDP context from AT+QIDNSCFG=1 -- 2.3.13 -- port 9), the
#   same 32 B test datagram (no position, no IMSI / ICCID) by AT+QISENDEX
#   (2.3.9: <RAI_info> 0 = none, 1 = no further UL / DL; NB-IoT only, note
#   2; example 3.10) 3x without and 3x with RAI 1, alternating; after each
#   the release +QCSCON: 1,0 (limit RAI_REL_S) -> t_rel and its energy.
#   Cat-M: one try with RAI 1, only the answer and t_rel are kept.
# Does not: send the result (mode_p puts the rai_probe message into the P
#   batch), wait for an answer (RAI 1 asks for none).
# Public: due(plmn, rat), probe(ctx, slot) -> message or None; verdict().
# Called by: mode_p.
import time

import config as cfg
import store
from report import base_msg
from util import age_s, log, median, now_epoch

CONN_ID = 5                   # a socket of its own (MQTT client 0 apart)
RAI_REL_S = 30                # a release must come within this
RAI_PORT = 9                  # discard
PAYLOAD = b"dp-iot rai probe -- test data 32"[:32]
CAMPAIGN_S = 7 * 24 * 3600    # once per combo and campaign (default)
HONOUR_S = 3.0                # honoured: RAI median <= 3 s ...
HONOUR_FRAC = 0.5             # ... and <= 50 % of the median without
IGNORE_FRAC = 0.2             # ignored: the medians differ by < 20 %


def due(plmn, rat):
    """RAI_TEST on and no probe of this combo within the campaign."""
    if not getattr(cfg, "RAI_TEST", True):
        return False
    e = store.probed().get("%s/%s" % (plmn, rat)) or {}
    a = age_s(e.get("rai_t"))
    return a is None or a >= getattr(cfg, "CAMPAIGN_S", CAMPAIGN_S)


def verdict(t0s, t1s, err=None):
    """t0s / t1s = releases without / with RAI 1 (s, None = timeout)."""
    if err:
        return "error"
    a = [x for x in t0s if x is not None]
    b = [x for x in t1s if x is not None]
    if not a or not b:
        return "partial"
    m0, m1 = median(a), median(b)
    if m0 <= HONOUR_S:
        return "not_measurable"         # nothing to shorten (TMCZ NB 1.4 s)
    if m1 <= HONOUR_S and m1 <= HONOUR_FRAC * m0:
        return "honoured"
    if abs(m0 - m1) < IGNORE_FRAC * m0:
        return "ignored"
    return "partial"


def _target(modem):
    """(host, port): RAI_TARGET, else the primary DNS of context 1."""
    t = getattr(cfg, "RAI_TARGET", None)
    if t:
        return t[0], t[1]
    v = modem.payload(modem.at("AT+QIDNSCFG=1", wait=0.5), "+QIDNSCFG:")
    p = [x.strip().strip('"') for x in (v or "").split(",")]
    return (p[1], RAI_PORT) if len(p) >= 2 and p[1] else (None, None)


def _once(modem, meter, rai):
    """One datagram with <RAI_info> rai -> {"rai", "t_rel_s", "e_mj"[,
    "why"]}. The radio is idle before (waited for by the caller). "SEND OK"
    is not a final "OK" of At._answer -> read_lines; the release is the
    first +QCSCON: 1,0 booked by any read after the send (rrc_rel_at)."""
    hexs = "".join("%02X" % b for b in PAYLOAD)
    e0 = meter.e_mj if meter is not None else 0.0
    got = []

    def fin(ln):
        if ln.startswith("SEND ") or "ERROR" in ln:
            got.append(ln)
            return True
        return False
    modem.rrc_rel_at = None
    modem._drain()
    modem._write_all('AT+QISENDEX=%d,"%s",%d\r' % (CONN_ID, hexs, rai))
    modem.read_lines(fin, 10)
    out = {"rai": rai}
    if not got or got[0] != "SEND OK":
        out["why"] = (got[0] if got else "no_answer")[:40]
        return out
    t0 = time.ticks_ms()
    while modem.rrc_rel_at is None and \
            time.ticks_diff(time.ticks_ms(), t0) < RAI_REL_S * 1000:
        modem.urc_lines()
        modem._pause(50)
    rel = modem.rrc_rel_at
    out["t_rel_s"] = None if rel is None else \
        round(max(0, time.ticks_diff(rel, t0)) / 1000.0, 2)
    if meter is not None:
        out["e_mj"] = round(meter.e_mj - e0, 1)
    return out


def _idle(modem):
    """Wait (read only) until the RRC is idle -- each try starts from idle."""
    if modem.rrc_state() == 1:
        modem.wait_rrc_release(RAI_REL_S, settle_s=0)


def probe(ctx, slot):
    """The probe of the current combo. -> the rai_probe message (or None
    when not due / no target). Marks rai_t in probed.json."""
    modem, meter = ctx["modem"], ctx.get("meter")
    plmn, rat = slot.get("plmn"), slot.get("rat")
    if not due(plmn, rat):
        return None
    host, port = _target(modem)
    m = base_msg(slot, "rai_probe")
    m["plmn"], m["rat"] = plmn, rat
    if not host:
        m["rai"] = "error"
        m["why"] = "no_target"
        return m
    m["target_port"] = port            # the host is the APN's DNS: not sent
    store.probed_add(plmn, rat, ok=store.probed_ok(plmn, rat),
                     rai_t=now_epoch())
    r = modem.at('AT+QIOPEN=1,%d,"UDP","%s",%d,0,0' % (CONN_ID, host, port),
                 wait=1.0, expect=None) or ""
    u = modem.wait_urc("+QIOPEN: %d," % CONN_ID, 20) if "OK" in r else None
    if not u or not u.replace(" ", "").endswith(",0"):
        m["rai"] = "error"
        m["why"] = "qiopen:%s" % ((u or r).strip()[-20:] or "none")
        modem.at("AT+QICLOSE=%d" % CONN_ID, wait=2, expect=None)
        return m
    tries = []
    try:
        seq = (1,) if rat == "catm" else (0, 1, 0, 1, 0, 1)
        for rai in seq:
            _idle(modem)
            tries.append(_once(modem, meter, rai))
            if tries[-1].get("why"):
                break
    finally:
        modem.at("AT+QICLOSE=%d" % CONN_ID, wait=2, expect=None)
    m["tries"] = tries
    err = next((x["why"] for x in tries if x.get("why")), None)
    if rat == "catm":
        m["rai"] = "catm:%s" % (err or "send_ok")
    else:
        m["rai"] = verdict([x.get("t_rel_s") for x in tries
                            if x["rai"] == 0],
                           [x.get("t_rel_s") for x in tries
                            if x["rai"] == 1], err)
    if err:
        m["why"] = err
    log("P: RAI %s on %s/%s: %s" % (m["rai"], plmn, rat, ", ".join(
        "%d:%s" % (x["rai"], x.get("t_rel_s")) for x in tries)))
    return m
