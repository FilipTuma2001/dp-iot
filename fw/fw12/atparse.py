# atparse.py -- parsing of AT answers (pure functions).
# Role: +CEREG (stat, fields, timers, reject cause), +COPS (fields, kind),
#   the why of a PSM point, the +QMTPUB result, the RAT from a technology
#   string, valid RSRP / RSRQ.
# Does not: send anything or keep state.
# Public: cereg_stat, cereg_fields, cereg_timers, cereg_reject,
#   cereg_cause, cops_fields, cops_kind, psm_why, pub_result,
#   rat_from_tech, valid_rsrp, valid_rsrq, qeng_serving, qeng_neighbours.
# Called by: at, mdm_power, mdm_reg, mdm_sel, mdm_data, mdm_probe, mode_b.
from timers import T3324_UNITS, T3412_UNITS, dec_timer


# Scale ends are saturation codes, not measurements (3GPP TS 36.133).
def valid_rsrp(v):
    return v is not None and -141 < v < -44


def valid_rsrq(v):
    """RSRQ: upper -3 dB is saturation; the extended range reaches -34 dB
    (Rel-11+, common on NB-IoT), so -21 is NOT the lower limit."""
    return v is not None and -34 < v < -3


def cereg_stat(resp):
    """<stat> from +CEREG (query or URC), or None."""
    return (cereg_fields(resp) or {}).get("stat")


def cereg_fields(resp):
    """+CEREG: -> {'stat', 'tac', 'cellid'}, or None.

    Query and URC have DIFFERENT field counts (3GPP TS 27.007):
        query:  +CEREG: <n>,<stat>[,<tac>,<ci>,<AcT>...]
        URC:    +CEREG: <stat>[,<tac>,<ci>,<AcT>...]
    Decide on the RAW text: after <stat> comes the TAC in quotes (a numeric
    TAC like "1000" would pass isdigit(), pitfall 60). All lines are
    scanned and the query format wins (an URC may arrive first)."""
    best = None
    for line in (resp or "").splitlines():
        line = line.strip()
        if not line.startswith("+CEREG:"):
            continue
        raw = [x.strip() for x in line[7:].strip().split(",")]
        p = [x.strip('"') for x in raw]
        if not p or not p[0].isdigit():
            continue
        if len(raw) >= 2 and raw[1].startswith('"'):
            i = 0                        # +CEREG: <stat>,"<tac>" = URC
        elif len(raw) >= 2 and p[1].isdigit():
            i = 1                        # +CEREG: <n>,<stat> = query
        else:
            i = 0                        # +CEREG: <stat> or <stat>,,,
        out = {"stat": p[i]}
        if len(p) >= i + 3 and p[i + 1] and p[i + 2]:
            out["tac"], out["cellid"] = p[i + 1], p[i + 2]
        if i == 1:
            return out                   # query format -- authoritative
        if best is None:
            best = out                   # URC format -- fallback
    return best


def cereg_timers(line):
    """PSM timers of one +CEREG line (URC or n=4 query): the last two 8-bit
    fields are <Active-Time>,<Periodic-TAU> (AT manual, CEREG). Returns
    {"granted_act_s", "granted_tau_s"} or {} (no bits, not registered)."""
    if not line or not line.strip().startswith("+CEREG:"):
        return {}
    st = cereg_stat(line)
    if st not in ("1", "5"):
        return {}
    bits = [x.strip().strip('"') for x in line.strip()[7:].split(",")]
    bits = [x for x in bits if len(x) == 8 and set(x) <= {"0", "1"}]
    if len(bits) < 2:
        return {}
    return {"granted_act_s": dec_timer(bits[-2], T3324_UNITS),
            "granted_tau_s": dec_timer(bits[-1], T3412_UNITS)}


def cops_fields(resp):
    """+COPS: <mode>[,<format>,<oper>[,<AcT>]] -> (mode, plmn, act); plmn
    only for a numeric <oper> (format 2), else None."""
    v = None
    for ln in (resp or "").splitlines():
        ln = ln.strip()
        if ln.startswith("+COPS:"):
            v = ln[6:].strip()
            break
    if not v:
        return None, None, None
    p = [x.strip().strip('"') for x in v.split(",")]
    mode = int(p[0]) if p[0].isdigit() else None
    plmn = p[2] if len(p) >= 3 and p[2].isdigit() else None
    act = int(p[3]) if len(p) >= 4 and p[3].isdigit() else None
    return mode, plmn, act


def psm_why(r):
    """Why PSM negotiation did (not) give values. Pure.
      ok                 granted values arrived
      rejected           registered, the network gave no PSM
      camped_no_granted  QNWINFO saw a network, +CEREG stayed silent
      reg_timeout        registration was not detected at all"""
    if r.get("granted_tau_s") is not None or r.get("granted_act_s") is not None:
        return "ok"
    if r.get("reg_ok"):
        return "camped_no_granted" if r.get("how") == "camped" else "rejected"
    return "reg_timeout"


def cereg_reject(resp):
    """+CEREG QUERY with n=4 -> (stat, reject_cause or None). Query layout
    (AT manual, CEREG): <n>,<stat>,[<tac>],[<ci>],[<AcT>],[<cause_type>],
    [<reject_cause>],...; cause_type 0 = an EMM cause (3GPP 24.301). The
    URC has no <n> and a quoted TAC second (pitfall 60) -- skipped."""
    for line in (resp or "").splitlines():
        line = line.strip()
        if not line.startswith("+CEREG:"):
            continue
        raw = [x.strip() for x in line[7:].split(",")]
        if len(raw) < 2 or raw[1].startswith('"') or not raw[1].isdigit():
            continue
        cause = None
        if len(raw) >= 7 and raw[5] == "0" and raw[6].isdigit():
            cause = int(raw[6])
        return raw[1], cause
    return None, None


def cereg_cause(resp):
    """+CEREG QUERY (n=4, AT manual 9.8) -> (stat, cause_type, reject_cause):
    <n>,<stat>,[<tac>],[<ci>],[<AcT>],[<cause_type>],[<reject_cause>],...
    cause_type 0 = EMM cause, 1 = manufacturer-specific; both only when the
    answer carries them, else (stat, None, None)."""
    for line in (resp or "").splitlines():
        line = line.strip()
        if not line.startswith("+CEREG:"):
            continue
        raw = [x.strip() for x in line[7:].split(",")]
        if len(raw) < 2 or raw[1].startswith('"') or not raw[1].isdigit():
            continue
        if len(raw) >= 7 and raw[5].isdigit() and raw[6].isdigit():
            return raw[1], int(raw[5]), int(raw[6])
        return raw[1], None, None
    return None, None, None


def pub_result(line):
    """"+QMTPUB: <idx>,<msgID>,<result>[,<value>]" -> result or None.
    0 = sent and acked, 1 = retransmission (value = count, NOT final),
    2 = failed (MQTT AN 3.2.8)."""
    try:
        return int(line.split(":", 1)[1].split(",")[2].strip())
    except Exception:
        return None


def cops_kind(raw):
    """psm_wake / reboot / unknown from an AT+COPS? answer (pitfall 92).
    A reboot loses <format> from AT+COPS=3,2:
        +COPS: 1,2,"23001",8      number -> format kept -> woke from PSM
        +COPS: 1,0,"T-Mobile CZ"  name   -> format lost -> module rebooted
        +COPS: 1                  none   -> not registered yet -> unknown
    "unknown" is never taken for a reboot."""
    if not raw or "+COPS:" not in raw:
        return "unknown"
    p = [x.strip().strip('"') for x in
         raw.split("+COPS:")[1].split("\n")[0].split(",")]
    if len(p) < 3 or not p[2]:
        return "unknown"
    return "psm_wake" if p[2].isdigit() else "reboot"


def rat_from_tech(tech):
    """AT+QNWINFO technology string -> 'catm' / 'nbiot' / None."""
    if not tech:
        return None
    t = tech.strip().strip('"').upper()
    if "NB" in t:                       # "NBIoT", "NB-IoT"
        return "nbiot"
    for m in ("EMTC", "CATM", "CAT-M", "CAT M", "LTE-M"):
        if m in t:
            return "catm"
    return None


def qeng_serving(resp):
    """AT+QENG="servingcell" (QuecCell AN 2.3), LTE Cat M1 / NB2:
    "servingcell",<state>[,<RAT>,<is_tdd>,<MCC>,<MNC>,<cellID>,<PCI>,
    <EARFCN>,<freq_band_ind>,<UL_bandwidth>,<DL_bandwidth>,<TAC>,<RSRP>,
    <RSRQ>,<RSSI>,<SINR>,<srxlev>]. -> {"state"[, "cellid", "pci", "tac",
    "srxlev", "bw_dl", "rsrp", "sinr"]} or None (no such line). state:
    SEARCH / LIMSRV / NOCONN / CONNECT; SEARCH has no cell part."""
    for ln in (resp or "").splitlines():
        ln = ln.strip()
        if not ln.startswith('+QENG: "servingcell",'):
            continue
        p = [x.strip().strip('"') for x in ln[21:].split(",")]
        out = {"state": p[0]}
        if len(p) >= 17:
            out["cellid"], out["tac"] = p[5], p[11]
            for k, i in (("pci", 6), ("srxlev", 16), ("bw_dl", 10),
                         ("rsrp", 12), ("sinr", 15)):
                try:
                    out[k] = int(p[i])
                except ValueError:
                    pass
        return out
    return None


def qeng_neighbours(resp, n=6):
    """AT+QENG="neighbourcell" (QuecCell AN 2.3), LTE: "neighbourcell
    intra" / "inter",<RAT>,<EARFCN>,<PCI>,<RSRQ>,<RSRP>,... (RSRQ BEFORE
    RSRP here, unlike servingcell). -> [[earfcn, pci, rsrp], ...] (at most
    n, in the module's order), [] = no neighbour, None = no answer."""
    if not resp or "OK" not in resp:
        return None
    out = []
    for ln in resp.splitlines():
        ln = ln.strip()
        if not ln.startswith('+QENG: "neighbourcell'):
            continue
        p = [x.strip().strip('"') for x in ln.split(",")]
        try:
            out.append([int(p[2]), int(p[3]), int(p[5])])
        except (IndexError, ValueError):
            continue
        if len(out) >= n:
            break
    return out
