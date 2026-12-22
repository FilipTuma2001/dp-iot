# bridge.py -- Azure IoT Hub (Event Hub endpoint) -> InfluxDB 2.
# Receives messages, parses the JSON and writes them by the "type" field
# into the measurement from the MEASUREMENT table below; anything not in it
# falls into "raw". An operator scan (field "scan") becomes the "scan"
# measurement, one point per operator.
#
# Every message gets a POSITION (geo.lat/lon/acc_m + tag geo_src): the
# "gnss" block wins, otherwise net.cellid + net.tac go through an API with
# a persistent cache. Details in geo.py; without a key only GNSS works.
#
# The point time comes from "ts", not from the write: delayed messages
# after an outage would pile up in one second. Side effect: a point is
# identified by measurement + tags + time, so QoS 1 duplicates and Event
# Hub replays OVERWRITE instead of doubling.

import json
import os
import sys
import time
from datetime import datetime, timedelta, timezone

from azure.eventhub import EventHubConsumerClient
from influxdb_client import InfluxDBClient, Point, WritePrecision
from influxdb_client.client.write_api import SYNCHRONOUS

import c2d
import geo

EH_CONN = os.environ["EVENTHUB_CONN_STR"]
GROUP = os.environ.get("CONSUMER_GROUP", "$Default")
INFLUX_URL = os.environ.get("INFLUX_URL", "http://influxdb:8086")
INFLUX_TOKEN = os.environ["INFLUX_TOKEN"]
ORG = os.environ.get("INFLUX_ORG", "dp")
BUCKET = os.environ.get("INFLUX_BUCKET", "iot")
# The key lives in .env on the RPi, not in the repository. Without it CellID
# cannot be translated and the bridge says so once -- GNSS keeps working.
GEO_KEY = os.environ.get("GOOGLE_GEOLOCATION_KEY") or ""
GEO_CACHE = os.environ.get("GEO_CACHE_PATH", "/data/geo_cache.json")
# Backup CellID provider (Unwired Labs / OpenCelliD), tried only when Google
# does NOT know the cell -- common for NB-IoT and Cat-M (Google's database is
# crowdsourced from phones that never use these carriers). No token = off.
UNWIRED_TOKEN = os.environ.get("UNWIRED_TOKEN") or ""
UNWIRED_REGION = os.environ.get("UNWIRED_REGION", "eu1")

# <AcT> of AT+COPS (Quectel BG9x: 8 = eMTC, 9 = NB-IoT; 7 = E-UTRAN, 27.007)
ACT_RAT = {7: "catm", 8: "catm", 9: "nbiot"}

# Message type -> measurement. Anything NOT here falls into `raw`: no tags,
# no structure, not queryable (until 3. 9. every slot change and mode
# failure ended there).
# rat_switch, plmn_switch and psm_entry stay for the historical data of
# FW 10 / 11.02. A new measurement must not be called rat_switch (other
# fields -> type conflict in InfluxDB).
# range_summary (11.03): the ONLY source of the network-limits table -- one
# message per mode C run and combo (M5). revive (11.03): a deaf module was
# brought back; level/why/cops_kind tell PSM from a stuck baseband.
# crash (11.04 S3): the previous run was ended by the watchdog; step/mode
# say where (breadcrumbs in the watchdog scratch registers).
#
# NOTE: comments belong ABOVE, not inside the braces -- test_dashboards.py
# reads this dict as text (split on commas).
MEASUREMENT = {"telemetry": "telemetry", "network_snapshot": "snapshot",
               "rat_switch": "rat_switch", "range_probe": "range_probe",
               "network_profile": "profile", "plmn_switch": "plmn_switch",
               "gnss_fix": "gnss",
               "state_change": "state_change", "mode_fail": "mode_fail",
               "rescue": "rescue",
               "psm_entry": "psm_entry",
               "range_summary": "range_summary", "revive": "revive",
               "crash": "crash",
               # FW 12.2: RAI (R1), the PSM cycle (R2), the slot close
               # (R4), the NAT probe (R3, by hand); nat_req stays raw
               "rai_probe": "rai", "psm_cycle": "psm_cycle",
               "slot_close": "slot_close", "nat_probe": "nat_probe"}

_geolog = lambda *a: print(*a, flush=True)          # noqa: E731
GEO = geo.Geolocator(
    GEO_KEY, GEO_CACHE, log=_geolog,
    backup=geo.UnwiredProvider(UNWIRED_TOKEN, UNWIRED_REGION, log=_geolog))

influx = InfluxDBClient(url=INFLUX_URL, token=INFLUX_TOKEN, org=ORG)
write = influx.write_api(write_options=SYNCHRONOUS)
query = influx.query_api()

# Messages whose write is verified by reading back: rare and expensive (a
# probe point costs a registration, a profile half an hour, a revive is the
# evidence of an outage). Losing them silently is worse than losing a
# telemetry that comes again in ten minutes -- and silently is exactly how
# three days were lost on 20.-23. 8. Telemetry and mode_fail are not
# verified (144x a day / diagnostics).
VERIFY_TYPES = ("network_snapshot", "rat_switch", "range_probe",
                "network_profile", "state_change", "range_summary",
                "revive", "crash")
STATS = {"ok": 0, "parse_err": 0, "write_err": 0, "missing": 0, "no_ts": 0,
         "dup": 0}

# 11.04 S2: mode C/P results go to the node's queue BEFORE they are sent,
# each with bid (boot-seq-n of the batch) and bi (index). A publish that
# went through right before a crash is sent again from the queue -- the
# second copy is dropped here. Bounded memory; after a bridge restart the
# replayed copy overwrites the same point anyway (point time = ts).
DEDUP_MAX = 5000
_SEEN = {}
_SEEN_ORDER = []


def batch_dup(device_id, body):
    """True when (device, bid, bi) was already written. Pure but for the
    bounded memory; messages without bid are never duplicates."""
    bid, bi = body.get("bid"), body.get("bi")
    if bid is None or bi is None:
        return False
    key = (device_id, str(bid), str(bi))
    if key in _SEEN:
        return True
    _SEEN[key] = 1
    _SEEN_ORDER.append(key)
    while len(_SEEN_ORDER) > DEDUP_MAX:
        _SEEN.pop(_SEEN_ORDER.pop(0), None)
    return False
# Messages that get a position. rat_switch and range_probe happen in the
# middle of switching, when the cell is unsettled -- a position there would
# be unreliable and the neighbouring telemetry has one anyway.
GEO_TYPES = ("telemetry", "network_profile", "network_snapshot", "gnss_fix")


# Hours of Event Hub to re-read after a start. More = a longer bridge outage
# is caught up, but every restart costs that replay.
REPLAY_H = float(os.getenv("REPLAY_H", "2"))


def parse_ts(s):
    """ISO 8601 from the payload -> datetime; None for nonsense (unsynced RTC).
    A year < 2025 means sync_rtc() failed on the Pico and the RTC runs from
    2021 -- the data would land five years back, outside every window.
    Then the less precise delivery time is better than a silent drop."""
    try:
        d = datetime.strptime(s, "%Y-%m-%dT%H:%M:%SZ").replace(tzinfo=timezone.utc)
    except (TypeError, ValueError):
        STATS["no_ts"] += 1
        return None
    if d.year >= 2025:
        return d
    # The fallback to the write time is right, but it MUST show in the
    # numbers: without a valid ts a point is no longer idempotent -- every
    # replay creates a new one (1. 9. 2026: seq 1108 three times).
    STATS["no_ts"] += 1
    return None


def replay_from(hours=None):
    """Where to start reading the Event Hub after a start (UTC). Pure."""
    h = REPLAY_H if hours is None else hours
    return datetime.now(timezone.utc) - timedelta(hours=h)


def stamp(point, ts):
    """Point time from the payload; without a valid ts the write time stays."""
    return point.time(ts, WritePrecision.S) if ts is not None else point


def tagval(v):
    """A missing tag splits the series in Grafana -- always return something."""
    return str(v) if v not in (None, "") else "unknown"


def boolval(v):
    """Bool -> tag; a missing value is "unknown", not "false".

    "Not measured" and "failed" are two states -- merging them would count
    a success rate from messages that do not contain it."""
    if v is None:
        return "unknown"
    return "true" if v else "false"


def flatten(prefix, obj, out, tags=None):
    """Nested dict -> flat fields: pwr.i_avg_ma etc.
    Booleans go to `tags`, never to fields -- see below."""
    for k, v in obj.items():
        key = f"{prefix}{k}" if not prefix else f"{prefix}.{k}"
        if isinstance(v, dict):
            flatten(key, v, out, tags)
        elif isinstance(v, bool):
            # NEVER a bool as a numeric field. InfluxDB remembers the field
            # type per shard, an int vs float conflict drops the whole point
            # (HTTP 422), and different shards picked different types --
            # 20.-23. 8. 2026 lost every snapshot and rat_switch that way.
            # A tag is a string and cannot collide with a numeric field.
            if tags is not None:
                tags[key] = "true" if v else "false"
        elif isinstance(v, (int, float)):
            # 5 and 5.0 from JSON would give one field two types -- all float
            out[key] = float(v)
        elif isinstance(v, list) and ".ph." in "." + key and len(v) == 2 \
                and all(isinstance(x, (int, float)) for x in v):
            # FW 12.2 R6: pwr.ph.<phase> = [mJ, s] -> two numeric fields
            out[key + "_mj"] = float(v[0])
            out[key + "_s"] = float(v[1])
        elif v is not None:
            out[key] = str(v)


# --- range_summary: display cells (dashboard "Rozsah site", 11.03) -------
# The cell text is composed HERE, not in Flux: it is testable offline and
# EVERY run writes EVERY txt.* field (a dash when not measured), so last()
# per field can never mix two runs (the max < min bug of 11.02, D0/4).
# Field names sort into the table row order; the dashboard maps them to
# Czech labels. Non-ASCII via escapes: ge, le, check mark, en dash, etc.
GE, LE, OK_MARK, DASH = "≥ ", "≤ ", " ✓", "—"
MODE_CZ = {"clamp": "clamp", "default": "výchozí hodnota",
           "any": "přijme cokoli", "variable": "proměnlivá",
           "unknown": "neurčeno", "rejected": "nepřiděleno",
           "skipped": "přeskočeno", "not_used": "eDRX nepoužívá"}
NO_VALUE_CZ = {"rejected": "✕ nepřiděleno",
               # 11.05 F7: in the shape of the PSM row (AT+CEDRXRDP AcT
               # type 0 although eDRX was requested); until 11.04 the text
               # was "∅ buňka eDRX nepoužívá" -- the dashboard maps both
               "not_used": "✕ eDRX síť nepřiděluje",
               "unknown": "? registrace nezjištěna",
               "skipped": DASH + " přeskočeno",
               # 11.04 T1: +CEREG echoed the request, the network confirmed
               # nothing (AT+QPSMS?, +QPSMTIMER) -- pitfall 123
               "not_granted": "✕ PSM síť nepřiděluje",
               # T1b: AT+QPSMS? gave no answer -- neither granted nor refused
               "grant_unconfirmed": "? nepotvrzeno (QPSMS? bez odpovědi)",
               # 11.04 S6: the module slept inside the point, values unread
               "psm_entered": "↓ usnul do PSM",
               # 11.05b A1: quiet on the floor, no URC, no network grant --
               # PSM, a silent PSM or the module off; NOT a grant
               "psm_silent": "↓ ticho na podlaze bez URC"}
# 11.05b A1: the note of a combo without PSM that went quiet anyway
SILENT_CZ = " · %d× ticho na podlaze bez URC"
# 11.05c A1: a TAU granted in legacy T3412 (decihours, not writable in
# T3412-ext) -- VF Cat-M: no +CEREG then, registration seen by AT+CGATT?
LEGACY_CZ = " · legacy T3412 (decihodiny)"
# 11.04 T2: a grant AT the coding cap is ">=" (3GPP 24.008): Active 6 min x
# 31, eDRX 1111 (NB-S1) / 1101 (WB-S1), PTW 1111 per RAT
CAPS = {"act_max": {"nbiot": 11160.0, "catm": 11160.0},
        "cycle_max": {"nbiot": 10485.76, "catm": 2621.44},
        "ptw_max": {"nbiot": 40.96, "catm": 20.48}}
PSM_CELLS = ("txt.01_tau_min", "txt.02_tau_default", "txt.03_tau_max",
             "txt.04_act_min", "txt.05_act_max", "txt.10_behavior")


def _num(v, dec):
    """Number with a Czech decimal comma, trailing zeros dropped."""
    s = ("%." + str(dec) + "f") % v
    if "." in s:
        s = s.rstrip("0").rstrip(".")
    return s.replace(".", ",")


def dur_cz(v):
    """PSM timer as a human length: 26,7 d / 4 h / 2 min / 30 s."""
    for step, unit in ((86400.0, " d"), (3600.0, " h"), (60.0, " min")):
        if v >= step:
            return _num(v / step, 1) + unit
    return _num(v, 0) + " s"


def secs_cz(v):
    """eDRX / PTW exactly as the 3GPP table: 10485,76 s (never rounded)."""
    return ("%.2f" % v).replace(".", ",") + " s"


VARIABLE_CZ = " · proměnlivé"


def span_cz(lo, hi, fmt):
    """Range text "78–114 min" (the unit once when both share it)."""
    a, b = fmt(float(lo)), fmt(float(hi))
    if a == b:
        return a
    ua, ub = a.rsplit(" ", 1), b.rsplit(" ", 1)
    if len(ua) == 2 and len(ub) == 2 and ua[1] == ub[1]:
        return "%s–%s" % (ua[0], b)
    return "%s–%s" % (a, b)


def cell(blk, prefix, fmt, rat=None):
    """One summary cell from a psm/edrx block, e.g. prefix tau_min.
    11.05 F7: a variable edge with its range (*_lo_s/_hi_s and the requests
    *_req_lo_s/_req_hi_s) reads "17–25 min pro 2 s–16 min · proměnlivé"
    instead of "17 min ?" (2. 10., VF CZ LTE-M)."""
    v = blk.get(prefix + "_s")
    mode = blk.get(prefix + "_mode")
    lo, hi = blk.get(prefix + "_lo_s"), blk.get(prefix + "_hi_s")
    rl, rh = blk.get(prefix + "_req_lo_s"), blk.get(prefix + "_req_hi_s")
    # 11.05b A7: one grant with its request is a range too ("40 d pro
    # 26,7 d · proměnlivé", VF Cat-M 4. 10.); without the request as 11.04
    if mode == "variable" and lo is not None and hi is not None \
            and (float(hi) > float(lo) or (rl is not None and rh is not None)):
        req = ""
        if rl is not None and rh is not None:
            req = " pro " + span_cz(rl, rh, fmt)
        return span_cz(lo, hi, fmt) + req + VARIABLE_CZ
    if v is None:
        return NO_VALUE_CZ.get(mode, DASH)
    b = blk.get(prefix + "_bound")
    cap = CAPS.get(prefix, {}).get(rat)
    if cap is not None and float(v) >= cap - 0.01:
        b = "ge"                   # T2: at the cap the real max may be more
    pre = GE if b == "ge" else LE if b == "le" else ""
    ok = blk.get(prefix + "_verified")
    mark = OK_MARK if ok is True else " ?" if ok is False else ""
    return pre + fmt(float(v)) + mark


def default_cell(psm):
    """The network default and the requests that get it: "8 h (pro < 3 h)"
    below the minimum, "8 h (pro > 10 d)" above the maximum."""
    d, below = psm.get("tau_default_s"), psm.get("tau_default_below_s")
    if d is not None:
        return dur_cz(float(d)) + (" (pro < %s)" % dur_cz(float(below))
                                   if below is not None else "")
    d, top = psm.get("tau_max_default_s"), psm.get("tau_max_s")
    if d is not None:
        return dur_cz(float(d)) + (" (pro > %s)" % dur_cz(float(top))
                                   if top is not None else "")
    return DASH


def confirm_text(conf):
    """Network confirmation of the answered PSM points (AT+QPSMS? and
    +QPSMTIMER), or "" when the run carried none."""
    if not conf or not (conf.get("points") or conf.get("not_granted")
                        or conf.get("unconfirmed") or conf.get("silent")):
        return ""
    t = " · potvrzeno QPSMS? %d/%d, +QPSMTIMER %d/%d" % (
        int(conf.get("nw_match") or 0), int(conf.get("points") or 0),
        int(conf.get("timer_match") or 0),
        int(conf.get("timer_expected") or 0))
    if conf.get("not_granted"):
        t += ", nepotvrzeno sítí %d" % int(conf["not_granted"])
    if conf.get("unconfirmed"):
        t += ", QPSMS? bez odpovědi %d" % int(conf["unconfirmed"])
    if conf.get("psm_entered"):
        t += ", usnul do PSM %d" % int(conf["psm_entered"])
    if conf.get("silent"):
        t += ", ticho na podlaze bez URC %d" % int(conf["silent"])
    return t


def summary_texts(body):
    """range_summary -> {"txt.NN_name": text}; ALWAYS all twelve keys."""
    psm = body.get("psm") or {}
    edrx = dict(body.get("edrx") or {})
    gates = body.get("gates") or {}
    run = body.get("run") or {}
    rat = body.get("rat")
    if edrx.get("why") == "not_used":
        for k in ("cycle_min", "cycle_max", "ptw_min", "ptw_max"):
            edrx.setdefault(k + "_mode", "not_used")
    out = {
        "txt.01_tau_min": cell(psm, "tau_min", dur_cz),
        "txt.02_tau_default": default_cell(psm),
        "txt.03_tau_max": cell(psm, "tau_max", dur_cz),
        "txt.04_act_min": cell(psm, "act_min", dur_cz),
        "txt.05_act_max": cell(psm, "act_max", dur_cz, rat),
        "txt.06_cycle_min": cell(edrx, "cycle_min", secs_cz),
        "txt.07_cycle_max": cell(edrx, "cycle_max", secs_cz, rat),
        "txt.08_ptw_min": cell(edrx, "ptw_min", secs_cz),
        "txt.09_ptw_max": cell(edrx, "ptw_max", secs_cz, rat),
    }
    modes = [MODE_CZ.get(psm.get(k + "_mode"), DASH)
             for k in ("tau_min", "tau_max")]
    out["txt.10_behavior"] = ("min: %s · max: %s" % tuple(modes)
                              if psm else DASH)
    if psm.get("tau_legacy"):
        out["txt.10_behavior"] += LEGACY_CZ
    if psm.get("why") == "not_granted":
        # T1: no point confirmed by the network -> every PSM row says so;
        # 11.05b A1: a quiet floor without a grant is only a note
        sil = int((body.get("confirm") or {}).get("silent") or 0)
        for k in PSM_CELLS:
            out[k] = NO_VALUE_CZ["not_granted"] + (SILENT_CZ % sil
                                                   if sil else "")
    if gates.get("tau320") and gates.get("act30"):
        g = "otevřeno (27–40 d, Active 30 s)"
        # 11.05a ACT_LOW (T3324 2 s, the point sleeps): only when reported
        if gates.get("act_low") is True:
            g = "otevřeno (27–40 d, Active 30 s, ACT_LOW 2 s)"
        elif gates.get("act_low") is False:
            g += "; ACT_LOW zavřeno (%s)" % gates.get("act_low_why", "?")
    elif gates.get("level") == "stable":
        g = "stable: TAU ≤ 12,9 d, bez Active 30 s"
    elif gates:
        g = "zavřeno (%s)" % gates.get("why", "?")
    else:
        g = DASH
    out["txt.11_gates"] = g
    r = "%d registrací, %s min" % (int(run.get("points") or 0),
                                         _num((run.get("t_s") or 0) / 60.0, 0))
    if run.get("stopped"):
        r += ", zastaveno: %s" % run["stopped"]
    if run.get("act_low_fail"):
        # 11.05a: off for the combo for 7 d, never an F4 repeat of C
        r += ", ACT_LOW selhal: %s" % run["act_low_fail"]
    out["txt.12_run"] = r + confirm_text(body.get("confirm"))
    return out


def probe_texts(body):
    """range_probe -> {"req_txt", "granted_txt"}: PSM as a length, eDRX
    and PTW in exact seconds; a point without an answer says why."""
    fmt = dur_cz if str(body.get("param", "")).startswith("psm_") else secs_cz
    req = body.get("req_s")
    out = {"req_txt": fmt(float(req)) if req is not None else DASH}
    g = body.get("granted_s")
    if g is not None:
        out["granted_txt"] = fmt(float(g))
    elif body.get("skipped"):
        out["granted_txt"] = NO_VALUE_CZ["skipped"]
    elif body.get("why") == "reg_timeout":
        out["granted_txt"] = NO_VALUE_CZ["unknown"]
    else:
        out["granted_txt"] = NO_VALUE_CZ.get(body.get("why"), DASH)
    return out


def scan_points(device_id, scan, scan_rat, ts=None):
    """Operator scan -> one point per PLMN x technology found."""
    points = []
    for e in scan:
        if not isinstance(e, dict):
            continue
        act = e.get("act")
        p = (Point("scan")
             .tag("device", device_id)
             .tag("plmn", tagval(e.get("plmn")))
             .tag("rat", ACT_RAT.get(act, "unknown"))
             .tag("scan_rat", tagval(scan_rat))     # RAT the scan ran under
             .field("name", str(e.get("name", "")))
             .field("act", float(act) if act is not None else -1.0)
             .field("status", float(e.get("status") or 0)))
        points.append(stamp(p, ts))
    return points


def msg_type(body):
    """The message type. No "type" = telemetry (the firmware before the
    field) -- but only WITH a "seq": every telemetry has one. 11.05c C1:
    bench_coap v1 M3 shortened "type" / "seq" to "y" / "s" and three bench
    messages of 14. 10. became telemetry with plmn / fw "unknown". None
    (-> raw) without both."""
    t = body.get("type")
    if t is None and "seq" in body:
        return "telemetry"
    return t


# 11.05d D19: counters the node sends only when != 0 (all of them once an
# hour) -- a missing one IS 0, so panels and the daily check see the same
# series as before
ZERO_OPS = ("pending", "flushed", "fails", "dropped", "gnss_leak",
            "gnss_leak2", "mdm_rdy")


def fill_zeros(body):
    ops = body.get("ops")
    if isinstance(ops, dict):
        for k in ZERO_OPS:
            ops.setdefault(k, 0)
    if isinstance(body.get("conn"), dict):
        body["conn"].setdefault("rrc_pre", 0)


def _median(v):
    v = sorted(v)
    n = len(v)
    if not n:
        return None
    return v[n // 2] if n % 2 else (v[n // 2 - 1] + v[n // 2]) / 2.0


def rai_fields(body):
    """FW 12.2 R1: the tries [{"rai": 0|1, "t_rel_s"}] -> the medians of
    the release without and with RAI 1 (numbers a panel can show; the
    list itself stays a string field)."""
    out = {}
    tries = body.get("tries") if isinstance(body.get("tries"), list) else []
    for r in (0, 1):
        v = [float(t["t_rel_s"]) for t in tries if isinstance(t, dict)
             and t.get("rai") == r and isinstance(t.get("t_rel_s"),
                                                  (int, float))]
        out["n%d" % r] = float(len(v))
        m = _median(v)
        if m is not None:
            out["t%d_med_s" % r] = float(m)
    return out


def nat_fields(body):
    """FW 12.2 R3: the silences [[s, "ok"|"timeout"|..., ms]] -> the
    longest silence after which the message still came, the shortest one
    after which it did not."""
    ok, bad = [], []
    for s in body.get("silence") or []:
        if isinstance(s, list) and len(s) >= 2 \
                and isinstance(s[0], (int, float)):
            (ok if s[1] == "ok" else bad).append(float(s[0]))
    out = {}
    if ok:
        out["ok_max_s"] = max(ok)
    if bad:
        out["fail_min_s"] = min(bad)
    return out


def to_points(device_id, body, geolocator=None):
    """Returns a list of Points (an operator scan adds more).

    geolocator = a geo.Geolocator or None (then the position comes only from
    the gnss block). Passed as a parameter so the module tests offline."""
    measurement = MEASUREMENT.get(msg_type(body), "raw")
    ts = parse_ts(body.get("ts"))
    if measurement == "raw":
        return [stamp(Point("raw").tag("device", device_id)
                      .field("payload", json.dumps(body)), ts)]

    net = body.get("net") or {}
    if measurement == "telemetry":
        fill_zeros(body)
    p = Point(measurement).tag("device", device_id)
    # firmware version as a tag: versions measure differently (FW 09 samples
    # current during AT work too, +20-30 % e_mj). Tiny cardinality.
    p = p.tag("fw", tagval((body.get("ops") or {}).get("fw")))
    # 11.05d D2: where it was measured (BLE "site <name>"), a tag of every
    # message -- "co dovoli sit X na lokalite Y" without cutting time
    # (only when sent: data before 11.05d have no site at all)
    site = (body.get("ops") or {}).get("site")
    if site:
        p = p.tag("site", str(site))

    # tags for filtering (operator / RAT / band comparison)
    if measurement == "telemetry":
        for tag_key, src in (("oper", net.get("oper")), ("tech", net.get("tech")),
                             ("band", net.get("band"))):
            p = p.tag(tag_key, tagval(src))
        p = p.tag("rat", tagval(net.get("rat")))
        p = p.tag("plmn", tagval(net.get("oper")))   # QNWINFO oper = PLMN
    elif measurement in ("snapshot", "profile"):
        p = p.tag("rat", tagval(body.get("rat")))
        p = p.tag("plmn", tagval(body.get("plmn")))
        # The inactivity method is a TAG: ping and MQTT teardown values are
        # NOT comparable (37 % apart on short timers) and must not mix.
        trig = ((body.get("timers") or {}).get("trigger")
                or (body.get("inact") or {}).get("trigger"))
        if trig:
            p = p.tag("trigger", str(trig))
        # psm.why is a TAG for the same reason: "granted missing" is four
        # different faults (rejected / QNWINFO only / timeout / ok).
        pwhy = (body.get("psm") or {}).get("why")
        if pwhy:
            p = p.tag("psm_why", str(pwhy))
        # 11.05: the verdict of the REAL sleep in B is a tag (filter /
        # group); the rest of sleep.* is flattened like every block
        sv = (body.get("sleep") or {}).get("verdict") \
            if isinstance(body.get("sleep"), dict) else None
        if sv:
            p = p.tag("sleep_verdict", str(sv))
            # the sensor decides what the levels mean (INA219 on the 5 V of
            # the dev kit vs INA228 on the modem branch of board 2A)
            p = p.tag("sensor", tagval(body["sleep"].get("sensor")))
    elif measurement == "gnss":
        p = p.tag("plmn", tagval(body.get("plmn")))
        # rat_used: no fix on NB-IoT (shared Rx chain, pitfall 51), so mode
        # G runs in a Cat-M slot; fixes with and without a switch differ.
        ru = None
        for blk in ("gnss", "gnss_fail"):
            if isinstance(body.get(blk), dict) and body[blk].get("rat_used"):
                ru = body[blk]["rat_used"]
                break
        if ru:
            p = p.tag("rat_used", str(ru))
        # why of a failed fix: no_signal (indoors) / weak_signal / no_catm
        gwhy = (body.get("gnss_fail") or {}).get("why") \
            if isinstance(body.get("gnss_fail"), dict) else None
        if gwhy:
            p = p.tag("why", str(gwhy))
    elif measurement == "plmn_switch":
        p = p.tag("plmn_from", tagval(body.get("from")))
        p = p.tag("plmn_to", tagval(body.get("to")))
        p = p.tag("plmn", tagval(body.get("to")))    # so the $plmn filter works
        # rescue is a BOOL, i.e. a tag: a planned rotation and an escape from
        # an unusable network must not mix in the switch cost.
        p = p.tag("rescue", "true" if body.get("rescue") else "false")
        if body.get("why"):
            p = p.tag("why", str(body["why"]))
    elif measurement == "range_probe":
        # param and edge are tags: the plmn x rat x param x edge table
        p = p.tag("rat", tagval(body.get("rat")))
        p = p.tag("plmn", tagval(body.get("plmn")))
        p = p.tag("param", tagval(body.get("param")))
        p = p.tag("edge", tagval(body.get("edge")))
        # mode: sent by FW 10.04-11.02 per point; 11.03 classifies in
        # range_summary. Tagged only when present (no false "unknown").
        if body.get("mode"):
            p = p.tag("mode", str(body["mode"]))
        # clamp is a CLASSIFICATION (up/down/exact/rejected); as a string
        # field it would collide with the numeric granted_s in _value.
        # 11.03 sends none without a registration (M2).
        if body.get("clamp"):
            p = p.tag("clamp", str(body["clamp"]))
        # why tells "network did not grant" from "registration not seen"
        if body.get("why"):
            p = p.tag("why", str(body["why"]))
    elif measurement == "range_summary":
        # One row per run and combo. *_verified and gates.* are bools and
        # become tags via flatten(); *_mode / *_bound stay string fields.
        p = p.tag("plmn", tagval(body.get("plmn")))
        p = p.tag("rat", tagval(body.get("rat")))
    elif measurement == "revive":
        # level is a TAG (as text): 0 answered / 1 UART / 2 pulse / 3 RESET_N
        # / -1 nothing helped are different events; cops_kind tells PSM
        # (psm_wake) from a cold start (reboot). ok, saw_rdy, quiet_before,
        # pulse_valid are bools -> tags via flatten(). 11.04 S8: was = psm /
        # deaf (URC + current -- cops_kind says "reboot" after a PSM wake).
        p = p.tag("plmn", tagval(body.get("plmn")))
        p = p.tag("rat", tagval(body.get("rat")))
        p = p.tag("why", tagval(body.get("why")))
        p = p.tag("level", tagval(body.get("level")))
        p = p.tag("cops_kind", tagval(body.get("cops_kind")))
        p = p.tag("was", tagval(body.get("was")))
    elif measurement == "crash":
        # 11.04 S3: where the watchdog ended the previous run
        p = p.tag("plmn", tagval(body.get("plmn")))
        p = p.tag("rat", tagval(body.get("rat")))
        p = p.tag("mode", tagval(body.get("mode")))
        p = p.tag("step", tagval(body.get("step")))
    elif measurement == "psm_entry":
        p = p.tag("plmn", tagval(body.get("plmn")))
        p = p.tag("rat", tagval(body.get("rat")))
        # why: ok / no_psm / tau_long / no_wake / psm_disable_failed
        p = p.tag("why", tagval((body.get("psm") or {}).get("why")))
    elif measurement == "state_change":
        # Carries INTENT and RESULT: without want_* no success rate, without
        # plmn/rat the cost would belong to the network being switched to.
        p = p.tag("plmn", tagval(body.get("plmn")))
        p = p.tag("rat", tagval(body.get("rat")))
        p = p.tag("want_plmn", tagval(body.get("want_plmn")))
        p = p.tag("want_rat", tagval(body.get("want_rat")))
        p = p.tag("why", tagval(body.get("why")))
        # reg_jak (urc/cereg/camped): is t_register_s a registration or
        # just a query latency? (four constants came from that already)
        p = p.tag("reg_jak", tagval(body.get("reg_jak")))
        # explicit, not via flatten(): a missing value must be "unknown"
        for k in ("ok", "shoda", "pinned", "rat_in_table"):
            p = p.tag(k, boolval(body.get(k)))
    elif measurement == "mode_fail":
        # mode and why are tags: "profile crashed abroad" and "snapshot
        # crashed at home" are different faults
        p = p.tag("plmn", tagval(body.get("plmn")))
        p = p.tag("rat", tagval(body.get("rat")))
        p = p.tag("mode", tagval(body.get("mode")))
        p = p.tag("why", tagval(body.get("why")))
    elif measurement == "rescue":
        # stage is a tag: stage 1 (COPS=0) and stage 4 (forget, restart)
        p = p.tag("plmn", tagval(body.get("plmn")))
        p = p.tag("rat", tagval(body.get("rat")))
        p = p.tag("stage", tagval(body.get("stage")))
        p = p.tag("why", tagval(body.get("why")))
    elif measurement in ("rai", "psm_cycle", "slot_close", "nat_probe"):
        # FW 12.2: the combo the measurement belongs to (slot_close: the
        # combo of the slot that ended, not the next one)
        p = p.tag("plmn", tagval(body.get("plmn")))
        p = p.tag("rat", tagval(body.get("rat")))
    else:                                            # rat_switch
        p = p.tag("rat_from", tagval(body.get("from")))
        p = p.tag("rat_to", tagval(body.get("to")))
        p = p.tag("rat", tagval(body.get("to")))     # so the $rat filter works

    scan = body.pop("scan", None)
    fields, bool_tags = {}, {}
    flatten("", {k: v for k, v in body.items() if k not in ("type", "ts")},
            fields, bool_tags)
    if measurement in ("mode_fail", "rescue", "revive", "crash"):
        # a numeric field to count "how many in 24 h"
        fields["pocet"] = 1.0
    if measurement == "range_summary":
        fields.update(summary_texts(body))
    elif measurement == "range_probe":
        fields.update(probe_texts(body))
    elif measurement == "rai":
        fields.update(rai_fields(body))
    elif measurement == "nat_probe":
        fields.update(nat_fields(body))
    for k, v in bool_tags.items():                   # ok, pdp_ok, switch.ok ...
        p = p.tag(k, v)
    # tagged values stay fields too -- harmless, simpler queries
    for k, v in fields.items():
        p = p.field(k, v)

    # Assisted GNSS start is a TAG: TTFF with and without gpsOneXTRA differ
    # by minutes. Read from a fix and from gnss_fail ("tried unassisted").
    xtra = ((body.get("gnss") or {}).get("xtra")
            if isinstance(body.get("gnss"), dict) else None)
    if xtra is None and isinstance(body.get("gnss_fail"), dict):
        xtra = body["gnss_fail"].get("xtra")
    if xtra is not None:
        p = p.tag("xtra", "true" if xtra else "false")

    # --- position: GNSS > cache > API > nothing (SPEC_fw1001, 4b) ---------
    # geo_src (HOW: gnss / cell_cache / cell_api) and geo_provider (WHO:
    # gnss / google / unwired / unknown) are TAGS: the map must not mix
    # GNSS metres with CellID kilometres (~860 m vs ~15 km).
    if msg_type(body) in GEO_TYPES:
        pos, src = geo.locate_message(body, geolocator)
        if pos is not None:
            p = p.tag("geo_src", src)
            p = p.tag("geo_provider", tagval(pos.get("provider")))
            p = p.field("geo.lat", float(pos["lat"]))
            p = p.field("geo.lon", float(pos["lon"]))
            if pos.get("acc_m") is not None:
                p = p.field("geo.acc_m", float(pos["acc_m"]))

    points = [stamp(p, ts)]
    if isinstance(scan, list):
        points += scan_points(device_id, scan, body.get("rat"), ts)
    return points


def point_written(measurement, device_id, ts):
    """Is the point really in the database? True / False / None (cannot tell).

    InfluxDB answers 2xx even when it drops a point (a field type conflict)
    -- the server log says 'dropped=1', the client sees nothing. Reading
    back is the only reliable proof; without it every Cat-M snapshot was
    dropped silently for three days."""
    if ts is None:
        return None                     # no payload stamp, nothing to look for
    start = ts.strftime("%Y-%m-%dT%H:%M:%SZ")
    stop = (ts + timedelta(seconds=1)).strftime("%Y-%m-%dT%H:%M:%SZ")
    flux = ('from(bucket: "%s") |> range(start: %s, stop: %s) '
            '|> filter(fn: (r) => r._measurement == "%s" and r.device == "%s") '
            '|> limit(n: 1)' % (BUCKET, start, stop, measurement, device_id))
    for attempt in (0, 1):                      # one retry for a late commit
        try:
            for table in query.query(flux, org=ORG):
                if table.records:
                    return True
        except Exception as e:
            print(f"WARNING: write verification failed: {e}",
                  file=sys.stderr, flush=True)
            return None
        if attempt == 0:
            time.sleep(1.0)
    return False


def on_event(partition_context, event):
    device_id, body = "unknown", None
    try:
        device_id = event.system_properties.get(
            b"iothub-connection-device-id", b"unknown").decode()
        body = json.loads(event.body_as_str())
        points = to_points(device_id, body, GEO)
    except Exception as e:                      # message dropped, bridge goes on
        STATS["parse_err"] += 1
        print(f"PARSE ERROR ({device_id}): {e}", file=sys.stderr, flush=True)
        partition_context.update_checkpoint(event)
        return

    mtype = body.get("type", "?")
    if batch_dup(device_id, body):
        # 11.04 S2: a batch message sent again from the node's queue
        STATS["dup"] += 1
        print(f"DUP {device_id} type={mtype} bid={body.get('bid')} "
              f"bi={body.get('bi')} -- second copy dropped "
              f"[dup={STATS['dup']}]", flush=True)
        partition_context.update_checkpoint(event)
        return
    try:
        write.write(bucket=BUCKET, record=points)
    except Exception as e:
        STATS["write_err"] += 1
        print(f"WRITE ERROR ({device_id} {mtype} ts={body.get('ts','-')}): {e}",
              file=sys.stderr, flush=True)
        partition_context.update_checkpoint(event)
        return

    STATS["ok"] += 1
    if mtype in ("telemetry", "nat_req") and DLINK[0] is not None:
        # 11.05d D8: dl_req -> 3 C2D (a thread; replays and repeats skipped)
        try:
            ts = parse_ts(body.get("ts"))
            DLINK[0].handle(device_id, body,
                            ts.timestamp() if ts is not None else None)
        except Exception as e:
            print(f"DL ERROR ({device_id}): {e}", file=sys.stderr, flush=True)
    note = ""
    if mtype in VERIFY_TYPES:
        state = point_written(MEASUREMENT[mtype], device_id,
                              parse_ts(body.get("ts")))
        if state is False:
            STATS["missing"] += 1
            print(f"ERROR LOST: {device_id} {mtype} ts={body.get('ts','-')} "
                  f"the write returned OK but the point is NOT in the database "
                  f"-- check 'docker compose logs influxdb | grep dropped'",
                  file=sys.stderr, flush=True)
            note = " verified=MISSING"
        elif state is True:
            note = " verified=yes"
        else:
            note = " verified=n/a"

    geo_note = ""
    if GEO.calls or GEO.cache.hits:
        geo_note = (f" geo[api={GEO.calls} cache={GEO.cache.hits}"
                    f" err={GEO.errors}]")
    print(f"OK {device_id} type={mtype} seq={body.get('seq','-')} "
          f"points={len(points)}{note}{geo_note} "
          f"[ok={STATS['ok']} parse_err={STATS['parse_err']} "
          f"write_err={STATS['write_err']} lost={STATS['missing']} "
          f"no_ts={STATS['no_ts']}]",
          flush=True)
    partition_context.update_checkpoint(event)


# 11.05d D8: the C2D sender (c2d.Downlink), created in main()
DLINK = [None]


def dl_point(p):
    """One C2D attempt -> measurement dl_tx (time = now). ok / why are
    tags (why: ok / throttled / auth / no_sender / ...)."""
    pt = (Point("dl_tx").tag("device", p["device"])
          .tag("plmn", tagval(p.get("plmn"))).tag("rat", tagval(p.get("rat")))
          .tag("ok", "true" if p.get("ok") else "false")
          .tag("why", tagval(p.get("why")))
          .field("dl_id", float(p.get("dl_id") or 0))
          .field("k", float(p.get("k") or 0))
          .field("t_tx_ms", float(p.get("t_tx_ms") or 0))
          .field("t_send_ms", float(p.get("t_send_ms") or 0))
          .field("mode", str(p.get("mode") or "test"))   # FW 12.2 R3
          .field("n", 1.0))
    write.write(bucket=BUCKET, record=[pt])


def main():
    print("Bridge start: Event Hub ->", INFLUX_URL, "bucket", BUCKET, flush=True)
    DLINK[0] = c2d.Downlink.from_env(dl_point,
                                     log=lambda s: print(s, flush=True))
    print("Position: GNSS always; CellID translation %s (Google %s, backup %s, "
          "cache %s, %d records)"
          % ("on" if GEO.enabled() else "OFF (no keys)",
             "yes" if GEO_KEY else "no",
             GEO.backup.name if (GEO.backup and GEO.backup.enabled()) else "no",
             GEO_CACHE, len(GEO.cache.data)), flush=True)
    while True:
        try:
            client = EventHubConsumerClient.from_connection_string(
                EH_CONN, consumer_group=GROUP)
            with client:
                # WHERE TO START. "-1" (start of stream) re-read the whole
                # retention at every restart: update_checkpoint() without a
                # checkpoint store (Azure Blob) stores nothing (1. 9. 2026:
                # ~80 messages three times). The writes are idempotent (point
                # time from ts), but it costs time and geo API quota.
                # "now minus REPLAY_H" catches up a short bridge outage (the
                # Pico already deleted what it published) without reading
                # days back; "@latest" would lose messages sent during the
                # restart.
                client.receive(on_event=on_event,
                               starting_position=replay_from())
        except KeyboardInterrupt:
            break
        except Exception as e:
            print(f"Connection lost: {e} -- reconnect in 10 s", file=sys.stderr,
                  flush=True)
            time.sleep(10)


if __name__ == "__main__":
    main()
