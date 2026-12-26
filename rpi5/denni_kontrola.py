# -*- coding: utf-8 -*-
"""Daily check of the node: one command, one verdict (FW 11.05).

WHY IT EXISTS: a dashboard shows everything, but only when somebody looks
-- which did not happen on 17.-18. 9. and cost 25.5 h of data. This script
looks instead and says one thing: running or not. Every check answers a
question one would ask anyway and FAILS LOUDLY, never as a silent blank.

Three states on purpose:
  OK     as expected
  WARN   not a fault, but look at the dashboard
  ERROR  data is being lost right now -- act today

RUNS ON THE RPi (InfluxDB is there):

    scp rpi5/denni_kontrola.py rpi5/exclusions.py rpi5/exclusions.json \
        user@rpi5.local:~/rpi5/
    ssh user@rpi5.local 'cd ~/rpi5 && set -a && . ./.env && set +a && \
             python3 denni_kontrola.py'

11.04: excluded data sections come from exclusions.json (the same list as
the dashboards, T2); PSM counts as granted only with the network's
confirmation (T1); new rows "crash (S3)" and "psm_entered (S6)".

11.05: "PSM sleep (B)" -- the verdict of the real sleep in mode B per
combo; urc_only (the module says PSM, the current did not drop) is a WARN
(acceptance A5), so is an entry more than 10 s off T3324 (A3); a new IP
after the wake is information only (11.05c A2: on BG95 a PWRKEY wake brings
a new PDN even after a real PSM, K14). "board floor" -- calib_drift is a
WARN.
The mode B cost compares only snapshots WITHOUT the sleep watch and the
floor calibration (both add minutes on purpose).

12.3 S1: two nodes write to one bucket. Every query is limited to ONE
device (with_device); without --device the whole list runs for the kit and
for every other device heard in the last DEV_WINDOW, each under its own
heading. The kit is always checked -- a dead one must not vanish.

Options (the Czech names stay -- the crontab uses them):
    --device ID           only this device (its ID in IoT Hub)
    --tydenni, --weekly   add the checks that make no sense more often
                          than weekly
    --tiche, --quiet      print only lines that are not OK (for cron)

Exit code: 0 all OK, 1 at least one WARN, 2 at least one ERROR.
"""
import calendar
import csv
import io
import os
import re
import sys
import time
import urllib.error
import urllib.parse
import urllib.request

try:                                    # T2: one list with the dashboards
    import exclusions
    EXCL = exclusions.load()
except Exception as _e:                 # the check runs without it
    exclusions, EXCL = None, []
    _EXCL_ERR = str(_e)[:80]
else:
    _EXCL_ERR = exclusions.ERROR[0]

URL = os.environ.get("INFLUX_URL", "http://localhost:8086").rstrip("/")
TOKEN = os.environ.get("INFLUX_TOKEN", "")
ORG = os.environ.get("INFLUX_ORG", "dp")
BUCKET = os.environ.get("INFLUX_BUCKET", "iot")

# 12.3 S1: the kit, the window that finds the other nodes, the node being
# checked now (None = no filter, only for the query that looks for them)
DEVICE_KIT = "bg95-pico-01"
DEV_WINDOW = "-48h"
DEVICE = [DEVICE_KIT]

# Expected cadence from config.py of FW 11.03. Change here when it changes.
INTERVAL_A_S = 600          # telemetry
SLOT_S = 6300               # one rotation slot (PLMN x RAT)
COMBOS = 4                  # 23001 and 23003 times nbiot and catm
# 24 h per combo = 24*3600/SLOT_S/COMBOS slots = ~34 A cycles. The limit of
# 10 is low on purpose: it guards a total loss of a combo, not a dip.
MIN_MSGS_PER_COMBO = 10

# Mode C does NOT run daily: BLE "c" or inside mode P, once per
# PROFILE_TTL_S = 7 days per combo -> an 8 day window.
WINDOW_C = "-8d"
FW_CURRENT = "11.05d"
# mode C points of the 11.03 line, 11.04 and 11.05 count (same semantics);
# a prefix match -- 11.05a is in the family
FW_FAMILY_RE = r"/^11\.0[345]/"
# 11.05a ACT_LOW: the Active measured by time (PSM POWER DOWN - RRC
# release) may differ from the granted one by this much
ACT_LOW_TOL_S = 5.0
# 11.05b A5 / 11.05d D9: a cycle A this far above the median of its combo
# = GNSS left on (4., 16., 28. 10.: +54 mA). A difference, not a ratio: a
# leak over half of the combo's cycles of the day would move the median.
GNSS_LEAK_MA = 20.0
# 11.05d D3: days left of the SAS token (ops.sas_days, once a day)
SAS_WARN_D = 30
SAS_ERR_D = 7
# 11.05d D8: the downlink test (3 C2D) -- the share of complete ones per combo
DL_OK_SHARE = 0.90
# 11.05d D4: the minimum of A messages per combo = this share of what the
# rotation gives a combo in 24 h (4 combos: ~36 -> 10, as before)
MIN_SHARE = 0.3
# 11.05 acceptance A3: the PSM entry within +-10 s of t_release + T3324
SLEEP_ENTRY_TOL_S = 10.0
# Acceptance (SPEC_fw1102 G): share of reg_timeout among mode C points.
REG_TIMEOUT_SHARE = 0.10
# Hard caps of 11.03 (M0): no T3412 request above 40 d, no T3324 below 30 s
# -- except the ACT_LOW point of 11.05a (tag act_low: it sleeps on purpose).
TAU_CAP_S = 3456000
ACT_FLOOR_S = 30

# Mode B cost per combo, median of 11.01 (export 21. 9.), n = 1-2, +10 %.
# Mode B does not wait for +QPSMTIMER (only C/P do, author 25. 9.), so 11.03
# must stay within the 11.01 cost.
COST_B_1101 = {("23001", "catm"): (74700.0, 233.0),
               ("23001", "nbiot"): (74600.0, 229.0),
               ("23003", "catm"): (101200.0, 303.0),
               ("23003", "nbiot"): (89100.0, 245.0)}
COST_B_TOL = 1.10

# Heap after gc.collect(): below this the next big allocation may fail.
MEM_GC_WARN_B = 20000


def _rows(csv_text):
    """Annotated CSV from Influx -> list of dicts. Influx returns SEVERAL
    tables, each with its own header after an empty line."""
    out, header = [], None
    for r in csv.reader(io.StringIO(csv_text)):
        if not r or all(not c.strip() for c in r):
            header = None
            continue
        if r[0].startswith("#"):
            continue
        if header is None:
            header = r
            continue
        out.append(dict(zip(header, r)))
    return out


def with_device(q, device):
    """The device filter right after the range() of every from(BUCKET)."""
    if not device:
        return q
    return re.sub(r"(from\(bucket: BUCKET\) \|> range\([^()]*\))",
                  lambda m: m.group(1) + ' |> filter(fn: (r) => '
                  'r.device == "%s")' % device, q)


def devices():
    """The kit first, then the others heard in DEV_WINDOW -> (list, error)."""
    r, err = query('from(bucket: BUCKET) |> range(start: ' + DEV_WINDOW + ') '
                   '|> filter(fn: (r) => r._measurement == "telemetry" and '
                   'r._field == "seq") |> keep(columns: ["device"]) '
                   '|> group() |> distinct(column: "device")')
    found = set(x.get("_value") for x in r) - {None, "", DEVICE_KIT}
    return [DEVICE_KIT] + sorted(found), err


def query(q):
    """(rows, error). The error is NOT swallowed -- a failed query must not
    look like a query that found nothing."""
    q = with_device(q, DEVICE[0]).replace("BUCKET", '"%s"' % BUCKET)
    req = urllib.request.Request(
        "%s/api/v2/query?org=%s" % (URL, urllib.parse.quote(ORG)),
        data=q.encode("utf-8"),
        headers={"Authorization": "Token " + TOKEN,
                 "Content-Type": "application/vnd.flux",
                 "Accept": "application/csv"})
    try:
        with urllib.request.urlopen(req, timeout=60) as r:
            return _rows(r.read().decode("utf-8", "replace")), None
    except urllib.error.HTTPError as e:
        return [], e.read().decode("utf-8", "replace")[:160]
    except Exception as e:
        return [], str(e)[:160]


def num(r, key="_value", default=0.0):
    try:
        return float(r.get(key) or default)
    except ValueError:
        return default


def local(t):
    """UTC time from Influx -> "DD.MM. HH:MM" local time of the RPi."""
    try:
        v = calendar.timegm(time.strptime(t[:19], "%Y-%m-%dT%H:%M:%S"))
        return time.strftime("%d.%m. %H:%M", time.localtime(v))
    except ValueError:
        return t[:16]


def total(q):
    """Sum of _value over all tables -> (number, error)."""
    r, err = query(q)
    if err:
        return 0, err
    return int(sum(num(x) for x in r)), None


def combo_key(x):
    return (x.get("plmn") or "", x.get("rat") or "")


def excl_flux(measurement):
    """The Flux filter of exclusions.json ("" without the module)."""
    if exclusions is None or not EXCL:
        return ""
    return exclusions.flux_filter(EXCL, measurement).replace(
        exclusions.MARK, "").rstrip("\n") + " "


def excl_row(measurement, x):
    return bool(exclusions and EXCL and exclusions.excluded(
        EXCL, measurement, x.get("_time", ""), x.get("plmn"), x.get("rat")))


def unconfirmed(x, pre=""):
    """T1b: AT+QPSMS? gave NO answer -- neither granted nor refused."""
    return x.get(pre + "qpsms_ok") == "false" \
        or x.get("why") == "grant_unconfirmed"


def confirmed(x, pre=""):
    """T1: PSM confirmed by the NETWORK: QPSMS? values (nw_match),
    +QPSMTIMER, or PSM POWER DOWN (psm_by urc). +CEREG bits alone are an
    echo (pitfall 123). 11.05b A7: psm_entered by the CURRENT alone is a
    note, not a grant (pitfall 146, TMCZ Cat-M 6. 10. -- retroactive)."""
    why = x.get("why") or x.get("psm_why") or ""
    return (x.get(pre + "nw_match") in ("true", "false")
            or x.get(pre + "timer_seen") == "true"
            or x.get(pre + "psm_by") == "urc"
            or (x.get(pre + "nw_granted") == "true"
                and why not in ("psm_entered", "psm_silent")))


def urc_points(window):
    """11.05b: (time, plmn, rat) of the mode C points whose sleep the URC
    PSM POWER DOWN proved -- psm_by is a FIELD, the other evidence tags."""
    q = ('from(bucket: BUCKET) |> range(start: ' + window + ') '
         '|> filter(fn: (r) => r._measurement == "range_probe" '
         'and r._field == "psm_by") ' + excl_flux("range_probe") +
         '|> keep(columns: ["_time", "plmn", "rat", "_value"]) |> group()')
    r, err = query(q)
    if err:
        return None, err
    return set((x.get("_time"), x.get("plmn"), x.get("rat")) for x in r
               if x.get("_value") == "urc"), None


def mark_urc(rows, urcs):
    for x in rows:
        if (x.get("_time"), x.get("plmn"), x.get("rat")) in (urcs or ()):
            x["psm_by"] = "urc"
    return rows


# =====================================================================
#  CHECKS -- each returns (state, text); state OK / WARN / ERROR
# =====================================================================
def c_age(_):
    """The most important number of the day: when the node last spoke."""
    q = ('from(bucket: BUCKET) |> range(start: -7d) '
         '|> filter(fn: (r) => r._measurement == "telemetry" '
         'and r._field == "seq") |> group() |> last()')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    if not r:
        return "ERROR", "NOT ONE telemetry in 7 days"
    t = r[0].get("_time", "")
    try:
        # calendar.timegm, NOT time.mktime: Influx time is UTC
        sec = time.time() - calendar.timegm(
            time.strptime(t[:19], "%Y-%m-%dT%H:%M:%S"))
    except ValueError:
        return "WARN", "cannot read the time of the last message: %r" % t
    m = sec / 60.0
    if m > 6 * INTERVAL_A_S / 60:
        return "ERROR", "last message %.0f min ago (seq %s)" % (
            m, r[0].get("_value"))
    if m > 3 * INTERVAL_A_S / 60:
        return "WARN", "last message %.0f min ago" % m
    return "OK", "last message %.0f min ago (seq %s)" % (m, r[0].get("_value"))


def c_gaps(_):
    """Gaps in seq = messages created and never delivered. A negative step
    is a restart (seq starts again) and is not counted."""
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "telemetry" '
         'and r._field == "seq") '
         # keep() BEFORE group(): telemetry tables have different tag sets
         # and difference() over them crashed Influx (22. 9. 22:52)
         '|> keep(columns: ["_time", "_value"]) '
         '|> group() |> sort(columns: ["_time"]) '
         '|> difference(nonNegative: false) '
         '|> filter(fn: (r) => r._value > 1.0) |> group() |> count()')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    n = int(num(r[0])) if r else 0
    if n == 0:
        return "OK", "no gap in seq in 24 h"
    return ("WARN" if n <= 2 else "ERROR", "%d gaps in seq in 24 h" % n)


def c_dropped(_):
    """ops.dropped is the only real loss -- pending is just a delay."""
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "telemetry" '
         'and (r._field == "ops.dropped" or r._field == "ops.pending")) '
         '|> group(columns: ["_field"]) |> max()')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    h = {x.get("_field"): num(x) for x in r}
    d, p = h.get("ops.dropped", 0), h.get("ops.pending", 0)
    if d > 0:
        return "ERROR", "%d messages dropped (pending max %d)" % (d, p)
    if p >= 5:
        return "WARN", "nothing dropped, but pending rose to %d" % p
    return "OK", "nothing dropped, pending max %d" % p


def expected_combos():
    """11.05d D4: the combos of the country the node is in -- seen in 7 d
    with the MCC of the last telemetry (AT / DE have 6). None = unknown
    (-> COMBOS, the home rotation)."""
    q1 = ('from(bucket: BUCKET) |> range(start: -1d) '
          '|> filter(fn: (r) => r._measurement == "telemetry" '
          'and r._field == "seq") '
          '|> filter(fn: (r) => exists r.plmn and r.plmn != "unknown") '
          '|> keep(columns: ["_time", "_value", "plmn"]) |> group() '
          '|> sort(columns: ["_time"]) |> last() // last_mcc')
    r1, err = query(q1)
    if err or not r1 or not r1[-1].get("plmn"):
        return None
    mcc = r1[-1]["plmn"][:3]
    q2 = ('from(bucket: BUCKET) |> range(start: -7d) '
          '|> filter(fn: (r) => r._measurement == "telemetry" '
          'and r._field == "seq") '
          '|> filter(fn: (r) => exists r.plmn and exists r.rat) '
          '|> group(columns: ["plmn", "rat"]) |> count() // combos_7d')
    r2, err = query(q2)
    if err or not r2:
        return None
    out = sorted(set((x.get("plmn"), x.get("rat")) for x in r2
                     if (x.get("plmn") or "")[:3] == mcc))
    return out or None


def c_combos(_):
    """The rotation must visit EVERY combo -- of the country it is in
    (11.05d D4: AT / DE have 6, not 4)."""
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "telemetry" '
         'and r._field == "seq") '
         '|> filter(fn: (r) => exists r.plmn and exists r.rat) '
         '|> group(columns: ["plmn", "rat"]) |> count()')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    allc = sorted((x.get("plmn"), x.get("rat"), int(num(x))) for x in r)
    kk = [k for k in allc if k[0] not in (None, "", "unknown")]
    nolabel = sum(k[2] for k in allc if k[0] in (None, "", "unknown"))
    txt = ", ".join("%s/%s %d" % k for k in kk) or "nothing"
    if nolabel:
        txt += " (+%d without a network label)" % nolabel
    exp = expected_combos()
    n_exp, min_msgs = COMBOS, MIN_MSGS_PER_COMBO
    if exp:
        n_exp = len(exp)
        min_msgs = max(3, int(MIN_SHARE * 86400 / INTERVAL_A_S / n_exp))
        mccs = set(e[0][:3] for e in exp)
        kk = [k for k in kk if (k[0] or "")[:3] in mccs]
    thin = [k for k in kk if k[2] < min_msgs]
    if len(kk) < n_exp:
        return "WARN", "only %d combos of %d: %s" % (len(kk), n_exp, txt)
    if thin:
        return "WARN", "combos below %d messages: %s" % (min_msgs, txt)
    return "OK", txt


def c_mode_fail(_):
    """mode_fail by reason. Empty is the wanted state. edges_unsafe = the
    M0 gates were closed at MEASURE_LEVEL full (no proven pulse)."""
    # POINTS, not rows: one write carries several fields
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "mode_fail") '
         '|> group(columns: ["why", "_field"]) |> count() '
         '|> group(columns: ["why"]) |> max() '
         '|> group() |> sort(columns: ["_value"], desc: true)')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    if not r:
        return "OK", "no mode failure in 24 h"
    txt = ", ".join("%s %d" % (x.get("why") or "?", int(num(x))) for x in r)
    silent = sum(int(num(x)) for x in r
                 if (x.get("why") or "") == "modem_silent")
    if silent >= 3:
        return "ERROR", "modem silent %dx in 24 h (%s)" % (silent, txt)
    return "WARN", txt


def c_revive(_):
    """R1: revives of a deaf module by level. -1 (nothing helped) is an
    ERROR; any other level is a finding worth a look (which cops_kind?).
    11.03a: "esc" = the module hung in '>' and Esc freed it (Z2)."""
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "revive" '
         'and r._field == "pocet") '
         '|> keep(columns: ["_time", "level", "why", "cops_kind", "esc_ok"]) '
         '|> group() |> sort(columns: ["_time"])')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    if not r:
        return "OK", "no revive in 24 h"
    parts = ["%s L%s %s/%s%s" % (local(x.get("_time", "")), x.get("level"),
                                 x.get("why"), x.get("cops_kind"),
                                 " esc" if x.get("esc_ok") == "true" else "")
             for x in r[-6:]]
    txt = "%d revives: %s" % (len(r), "; ".join(parts))
    if any((x.get("level") or "") == "-1" for x in r):
        return "ERROR", "a revive FAILED (level -1) -- " + txt
    return "WARN", txt


def c_restarts(_):
    """R3: why the firmware restarted (ops.reset_why of the first telemetry
    after each boot). wdt = an unplanned watchdog reset. 11.03a (R11): how
    the module came up -- [Esc] it hung in '>', [RESET_N] only a reset
    brought it back; either one is a finding."""
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "telemetry" '
         'and r._field == "ops.reset_why") '
         '|> keep(columns: ["_time", "_value", "ops.esc_ok", '
         '"ops.boot_reset_n"]) |> group() '
         '|> sort(columns: ["_time"])')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    if not r:
        return "OK", "no restart in 24 h"
    whys = [x.get("_value") or "?" for x in r]

    def how(x):
        return ("%s%s" % (" [Esc]" if x.get("ops.esc_ok") == "true" else "",
                          " [RESET_N]" if x.get("ops.boot_reset_n") == "true"
                          else ""))
    txt = ", ".join("%s %s%s" % (local(x.get("_time", "")), x.get("_value"),
                                 how(x)) for x in r[-6:])
    bad = [w for w in whys if w in ("wdt", "revive_failed", "rescue4")
           or w.startswith("cause_")]
    hung = [x for x in r if how(x)]
    if bad or hung:
        return "WARN", "%d restarts (%s%s): %s" % (
            len(r), ",".join(bad), "%smodule hung at start %dx" % (
                ", " if bad else "", len(hung)) if hung else "", txt)
    return "OK", "%d restarts: %s" % (len(r), txt)


def c_memory(_):
    """R4: heap after gc.collect() -- the minimum of the day."""
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "telemetry" '
         'and r._field == "ops.mem_free_gc") '
         '|> keep(columns: ["_time", "_value"]) |> group() |> min()')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    if not r:
        return "WARN", "no ops.mem_free_gc in 24 h (FW older than 11.03?)"
    m = num(r[0])
    if m < MEM_GC_WARN_B:
        return "WARN", "heap after GC fell to %d B" % m
    return "OK", "heap after GC min %d B" % m


def c_gates(_):
    """R8: the M0 gates need a proven PWRKEY wake-up (ops.pwrkey_wake)."""
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "telemetry" '
         'and r._field == "seq") '
         '|> keep(columns: ["_time", "ops.pwrkey_wake"]) |> group() '
         '|> sort(columns: ["_time"]) |> last(column: "_time")')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    if not r:
        return "WARN", "no telemetry in 24 h"
    v = r[-1].get("ops.pwrkey_wake") or "?"
    if v == "true":
        return "OK", "pulse wake-up proven -> 27-40 d and Active 30 s open"
    return "WARN", ("pwrkey_wake=%s -> gates closed, TAU max only to "
                    "12.9 d (BLE 'o' after a revive at level 2 proves it)" % v)


def c_edrx(_):
    """eDRX granted in the snapshots. Zero or nothing = not negotiated."""
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "snapshot" '
         'and r._field == "edrx.granted_edrx_s") '
         '|> group(columns: ["plmn", "rat"]) |> last()')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    if not r:
        return "WARN", "no snapshot with eDRX in 24 h"
    txt = ", ".join("%s/%s %.2f s" % (x.get("plmn"), x.get("rat"), num(x))
                    for x in sorted(r, key=combo_key))
    if all(num(x) <= 0 for x in r):
        return "ERROR", "eDRX negotiated nowhere: %s" % txt
    if any(num(x) <= 0 for x in r):
        return "WARN", "eDRX missing on some combos: %s" % txt
    return "OK", txt


def c_psm_confirm(_):
    """The granted PSM timers confirmed by the network. Mode B by
    AT+QPSMS? (48 h); modes C/P point by point by AT+QPSMS? and
    +QPSMTIMER over the mode C window. 11.04 T1: a value confirmed by
    NOTHING (cereg_only -- the +CEREG bits echo the request, TMCZ Cat-M,
    pitfall 123) is never counted as agreeing; a combo with only such
    values is a network that gives no PSM (a finding, stays OK).
    "false" = the network said something else than the +CEREG bits
    (WARN)."""
    q = ('from(bucket: BUCKET) |> range(start: -48h) '
         '|> filter(fn: (r) => r._measurement == "snapshot" '
         'and r._field == "psm.granted_tau_s") '
         '|> keep(columns: ["_time", "plmn", "rat", "psm.nw_match", '
         '"psm.nw_granted", "psm.timer_seen", "psm.psm_entered", '
         '"psm.qpsms_ok"]) '
         '|> group()')
    rb, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    q = ('from(bucket: BUCKET) |> range(start: ' + WINDOW_C + ') '
         '|> filter(fn: (r) => r._measurement == "range_probe" '
         'and r._field == "granted_tau_s") ' + excl_flux("range_probe") +
         '|> keep(columns: ["_time", "plmn", "rat", "nw_match", '
         '"nw_granted", "timer_seen", "timer_match", "psm_entered", '
         '"qpsms_ok", "why"]) '
         '|> group()')
    rc, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    urcs, err = urc_points(WINDOW_C)
    if err:
        return "ERROR", "query failed: %s" % err
    mark_urc(rc, urcs)
    if not rb and not rc:
        return "WARN", "no granted TAU in B (48 h) nor in C (8 d)"
    b_no = [x for x in rb if x.get("psm.nw_match") == "false"]
    c_no = [x for x in rc if x.get("nw_match") == "false"]
    seen = [x for x in rc if x.get("timer_seen") == "true"]
    t_no = [x for x in rc if x.get("timer_match") == "false"]
    b_unk = [x for x in rb if not confirmed(x, "psm.")
             and unconfirmed(x, "psm.")]
    c_unk = [x for x in rc if not confirmed(x) and unconfirmed(x)]
    b_only = [x for x in rb if not confirmed(x, "psm.")
              and not unconfirmed(x, "psm.")]
    c_only = [x for x in rc if not confirmed(x) and not unconfirmed(x)]
    txt = ("B: %d snapshots, QPSMS? disagreed %d, cereg only %d | C/P: %d "
           "points, QPSMS? disagreed %d, +QPSMTIMER seen %d, disagreed %d, "
           "cereg only %d, unconfirmed %d"
           % (len(rb), len(b_no), len(b_only), len(rc), len(c_no),
              len(seen), len(t_no), len(c_only), len(c_unk)))
    if b_unk:
        txt += " (B unconfirmed %d)" % len(b_unk)
    per = {}
    for x in list(rb) + list(rc):
        if unconfirmed(x, "psm.") or unconfirmed(x):
            if not (confirmed(x, "psm.") or confirmed(x)):
                continue               # T1b: unknown says nothing
        k = combo_key(x)
        c = confirmed(x, "psm.") or confirmed(x)
        per.setdefault(k, [0, 0])[0 if c else 1] += 1
    none = sorted("%s/%s" % k for k, v in per.items()
                  if k[0] and v[0] == 0 and v[1])
    if none:
        txt += " | PSM not granted by the network: " + ", ".join(none)
    if b_no or c_no or t_no:
        return "WARN", txt
    return "OK", txt


def good_txt(v):
    """T2: a cell that is a result ("? ..." and "\u2014 ..." are not)."""
    return bool(v) and not v.startswith(("?", "\u2014"))


NO_PSM_TXT = "\u2715 PSM s\u00ed\u0165 nep\u0159id\u011bluje"


def no_psm_combos():
    """Combos where no PSM point of 90 days was confirmed by the network --
    the same rule as the dashboard "Co sit povoli" (T2): points with
    reg_ok, without grant_unconfirmed (T1b); tags judged here, not in the
    storage filter (29. 9.: reg_ok/why in one pushed-down filter gave 0)."""
    q = ('from(bucket: BUCKET) |> range(start: -90d) '
         '|> filter(fn: (r) => r._measurement == "range_probe" '
         'and r._field == "req_s") '
         '|> filter(fn: (r) => r.param =~ /^psm_/) ' + excl_flux("range_probe") +
         '|> keep(columns: ["_time", "plmn", "rat", "param", "reg_ok", "why", '
         '"nw_match", "nw_granted", "timer_seen", "psm_entered", "qpsms_ok"]) '
         '|> group()')
    r, err = query(q)
    if err or not r:
        return set()
    urcs, err = urc_points("-90d")
    mark_urc(r, urcs)
    per = {}
    for x in r:
        if x.get("reg_ok") != "true" or unconfirmed(x):
            continue
        v = per.setdefault(combo_key(x), [0, 0])
        v[0] += 1
        v[1] += 1 if confirmed(x) else 0
    return set(k for k, v in per.items() if k[0] and v[0] and not v[1])


def c_summary(_):
    """M5: one range_summary per combo within 8 days, and what it says.
    11.04 T2: per cell the LAST SUCCESSFUL value (a failure only when
    nothing succeeded), excluded sections left out -- like the dashboard."""
    q = ('from(bucket: BUCKET) |> range(start: ' + WINDOW_C + ') '
         '|> filter(fn: (r) => r._measurement == "range_summary" and '
         '(r._field == "txt.01_tau_min" or r._field == "txt.03_tau_max" '
         'or r._field == "txt.04_act_min" or r._field == "txt.11_gates")) '
         '|> keep(columns: ["_time", "_field", "_value", "plmn", "rat"]) '
         '|> group() |> sort(columns: ["_time"])')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    r = [x for x in r if not excl_row("range_summary", x)]
    if not r:
        return "WARN", ("no range_summary in 8 days (mode C runs via BLE 'c' "
                        "or inside mode P, once per 7 days)")
    per = {}
    for x in sorted(r, key=lambda y: y.get("_time") or ""):
        cells = per.setdefault(combo_key(x), {})
        v, f = x.get("_value"), x.get("_field")
        if good_txt(v) or not good_txt(cells.get(f)):
            cells[f] = v
    parts = []
    nopsm = no_psm_combos()
    for k in sorted(per):
        v = per[k]
        if k in nopsm:
            parts.append("%s/%s %s [%s]" % (k[0], k[1], NO_PSM_TXT,
                                            v.get("txt.11_gates", "-")))
            continue
        parts.append("%s/%s TAU %s..%s, Active min %s [%s]" % (
            k[0], k[1], v.get("txt.01_tau_min", "-"),
            v.get("txt.03_tau_max", "-"), v.get("txt.04_act_min", "-"),
            v.get("txt.11_gates", "-")))
    txt = "; ".join(parts)
    exp = expected_combos()
    n_exp = len(exp) if exp else COMBOS
    if len(per) < n_exp:
        return "WARN", "only %d combos of %d: %s" % (len(per), n_exp, txt)
    return "OK", txt


def c_rat_avail(_):
    """11.03b (B4): findings of the network list in the mode C window.
    rat_found = a RAT the list does not name works; rat_absent / rejected
    = 2 failed registrations in a row, skipped 7 days; country_unknown =
    a country outside the list, telemetry only. Findings, not faults."""
    q = ('from(bucket: BUCKET) |> range(start: ' + WINDOW_C + ') '
         '|> filter(fn: (r) => r._measurement == "state_change" '
         'and r._field == "t_state_s") '
         '|> filter(fn: (r) => r.why == "rat_found" or r.why == "rat_absent" '
         'or r.why == "rejected" or r.why == "country_unknown") '
         '|> keep(columns: ["_time", "why", "want_plmn", "want_rat", "plmn"]) '
         '|> group() |> sort(columns: ["_time"])')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    if not r:
        return "OK", "no RAT finding in 8 days (every combo as listed)"
    last = {}
    for x in r:
        if x.get("why") == "country_unknown":
            last[("country", x.get("plmn") or "?")] = x
        else:
            last[(x.get("want_plmn") or "?", x.get("want_rat") or "?")] = x
    parts = ["%s/%s %s (%s)" % (k[0], k[1], v.get("why"),
                                local(v.get("_time", "")))
             for k, v in sorted(last.items())]
    return "WARN", "; ".join(parts)


def c_reg_timeout(_):
    """Mode C: points ending in reg_timeout, per combo. reg_timeout is NOT
    an answer of the network (pitfalls 62, 97); 11.03 retries it once."""
    q = ('from(bucket: BUCKET) |> range(start: ' + WINDOW_C + ') '
         '|> filter(fn: (r) => r._measurement == "range_probe" '
         'and r._field == "req_s" and r.fw =~ ' + FW_FAMILY_RE + ') '
         + excl_flux("range_probe") +
         '|> group(columns: ["plmn", "rat", "why"]) |> count()')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    k = {}
    for x in r:
        kl = combo_key(x)
        w = x.get("why") or "?"
        k.setdefault(kl, {})
        k[kl][w] = k[kl].get(w, 0) + int(num(x))
    if not k:
        return "WARN", "no mode C point on fw 11.03* in 8 days"
    parts, over = [], []
    for kl in sorted(k):
        # 11.04: not_granted (T1) and psm_entered (S6) are answers too
        ok = sum(k[kl].get(w, 0) for w in ("ok", "not_granted",
                                             "psm_entered"))
        rt = k[kl].get("reg_timeout", 0)
        # T1b: an unanswered QPSMS? is unknown, listed apart
        unk = k[kl].get("grant_unconfirmed", 0)
        other = sum(v for w, v in k[kl].items()
                    if w not in ("ok", "reg_timeout", "not_granted",
                                 "psm_entered", "grant_unconfirmed"))
        m = ok + rt
        parts.append("%s/%s ok %d, reg_timeout %d%s%s"
                     % (kl[0], kl[1], ok, rt,
                        (", unconfirmed %d" % unk) if unk else "",
                        (", other %d" % other) if other else ""))
        if m and rt / float(m) > REG_TIMEOUT_SHARE:
            over.append("%s/%s %.0f %%" % (kl[0], kl[1], 100.0 * rt / m))
    txt = "; ".join(parts)
    if over:
        return "WARN", "reg_timeout above %.0f %% (%s) | %s" % (
            100 * REG_TIMEOUT_SHARE, ", ".join(over), txt)
    return "OK", txt


def c_crash(_):
    """S3 (11.04): the watchdog ended a run -- the step it was on
    (breadcrumbs in the watchdog scratch registers). The results were in
    the queue first (S2), so a crash delays data, it does not lose them."""
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "crash" '
         'and r._field == "pocet") '
         '|> keep(columns: ["_time", "mode", "step"]) '
         '|> group() |> sort(columns: ["_time"])')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    if not r:
        return "OK", "no watchdog crash in 24 h"
    parts = ["%s %s/%s" % (local(x.get("_time", "")), x.get("mode"),
                           x.get("step")) for x in r[-6:]]
    return "WARN", "%d watchdog crash(es): %s" % (len(r), "; ".join(parts))


def c_psm_entered(_):
    """S6 (11.04): the module slept in PSM inside a mode C point -- a
    RESULT (PSM granted and entered), the series went on. A finding."""
    q = ('from(bucket: BUCKET) |> range(start: ' + WINDOW_C + ') '
         '|> filter(fn: (r) => r._measurement == "range_probe" '
         'and r._field == "req_s" and r.why == "psm_entered") '
         + excl_flux("range_probe") +
         '|> group(columns: ["plmn", "rat", "why"]) |> count()')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    if not r:
        return "OK", "no point where the module slept (8 d)"
    return "OK", "slept inside a point: " + ", ".join(
        "%s/%s %dx" % (k[0], k[1], int(num(x)))
        for k, x in sorted((combo_key(x), x) for x in r))


def c_exclusions(_):
    """T2: the excluded data sections (exclusions.json) are readable."""
    if exclusions is None or _EXCL_ERR:
        return "WARN", "exclusions not loaded (%s) -- nothing is excluded" \
            % (_EXCL_ERR or "?")
    return "OK", "%d section(s) excluded: %s" % (len(EXCL), "; ".join(
        "%s %s/%s" % (e.get("from", "")[:16], e.get("plmn", "*"),
                      e.get("rat", "*")) for e in EXCL))


def c_acceptance(_):
    """Acceptance of 11.03 in one line.

    ERROR  a PSM request above 40 d or Active below 30 s (M0 caps); an
           unverified CPSMS=0 (disable_ok=false) or edrx_disable_failed.
    WARN   psm_disable_failed without a revive within 5 min (SPEC
           acceptance: every one must have a revive next to it).
    Info   how often the eDRX disable needed CFUN=1 (pitfall 80)."""
    rng = ('from(bucket: BUCKET) |> range(start: -24h) '
           '|> filter(fn: (r) => r._measurement == "range_probe" ')
    snap = ('from(bucket: BUCKET) |> range(start: -24h) '
            '|> filter(fn: (r) => r._measurement == "snapshot" '
            'and r._field == "pwr.e_mj") ')
    end = '|> keep(columns: ["_time"]) |> group()'
    items = (
        ("over_cap", (
            rng + 'and r._field == "req_tau_s") '
            '|> filter(fn: (r) => r._value > %d.0) ' % TAU_CAP_S + end,
            rng + 'and r._field == "req_act_s") '
            '|> filter(fn: (r) => r._value < %d.0) ' % ACT_FLOOR_S +
            # 11.05a: the ACT_LOW point asks 2 s and SLEEPS -- not a race
            '|> filter(fn: (r) => not exists r.act_low '
            'or r.act_low != "true") ' + end)),
        ("disable_ok=false", (
            snap + '|> filter(fn: (r) => r["psm.disable_ok"] == "false") '
            + end,
            rng + 'and r._field == "req_s") '
            '|> filter(fn: (r) => r.disable_ok == "false") ' + end)),
        ("edrx_disable_failed", (
            snap + '|> filter(fn: (r) => r.psm_why == "edrx_disable_failed") '
            + end,
            rng + 'and r._field == "req_s") '
            '|> filter(fn: (r) => r.why == "edrx_disable_failed") ' + end)),
        ("psm_disable_failed", (
            'from(bucket: BUCKET) |> range(start: -24h) '
            '|> filter(fn: (r) => r._measurement == "mode_fail" '
            'and r.why == "psm_disable_failed" and r._field == "pocet") '
            + end,)),
        ("revive", (
            'from(bucket: BUCKET) |> range(start: -24h) '
            '|> filter(fn: (r) => r._measurement == "revive" '
            'and r._field == "pocet") ' + end,)),
        ("needed_cfun1", (
            'from(bucket: BUCKET) |> range(start: -24h) '
            '|> filter(fn: (r) => r._measurement == "snapshot" '
            'and r._field == "psm.edrx_disable_why") '
            '|> filter(fn: (r) => r._value == "needed_cfun1") ' + end,
            rng + 'and r._field == "edrx_disable_why") '
            '|> filter(fn: (r) => r._value == "needed_cfun1") ' + end)),
    )
    times = {}
    for name, qs in items:
        t = []
        for q in qs:
            r, err = query(q)
            if err:
                return "ERROR", "query failed (%s): %s" % (name, err)
            t += [x.get("_time", "") for x in r if x.get("_time")]
        times[name] = t

    def epoch(t):
        try:
            return calendar.timegm(time.strptime(t[:19], "%Y-%m-%dT%H:%M:%S"))
        except ValueError:
            return None

    rv = [epoch(t) for t in times["revive"] if epoch(t)]
    lonely = [t for t in times["psm_disable_failed"]
              if not any(epoch(t) and abs(e - epoch(t)) <= 300 for e in rv)]

    def pop(name):
        t = times[name]
        if not t:
            return "%s 0" % name
        return "%s %d (last %s)" % (name, len(t), local(max(t)))

    txt = "%s, %s, %s, %s | eDRX only after CFUN=1: %dx" % (
        pop("over_cap"), pop("disable_ok=false"), pop("edrx_disable_failed"),
        pop("psm_disable_failed"), len(times["needed_cfun1"]))
    if times["over_cap"] or times["disable_ok=false"] \
            or times["edrx_disable_failed"]:
        return "ERROR", txt
    if lonely:
        return "WARN", "psm_disable_failed without a revive: %d | %s" % (
            len(lonely), txt)
    return "OK", txt


def c_cost_b(_):
    """Mode B cost per combo against 11.01 (+10 %)."""
    # 11.05: a B that watched the sleep (sleep_verdict other than
    # not_requested / not_tried) or calibrated the floor (calib.drift) runs
    # minutes longer on purpose -- compared only without them
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "snapshot" '
         'and (r._field == "pwr.e_mj" or r._field == "pwr.win_s")) '
         '|> filter(fn: (r) => exists r.plmn and exists r.rat) '
         '|> filter(fn: (r) => not exists r.sleep_verdict '
         'or r.sleep_verdict == "not_requested" '
         'or r.sleep_verdict == "not_tried") '
         '|> filter(fn: (r) => not exists r["calib.drift"]) '
         '|> group(columns: ["plmn", "rat", "_field"]) '
         '|> median(method: "exact_mean")')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    h = {}
    for x in r:
        h.setdefault(combo_key(x), {})[x.get("_field")] = num(x)
    if not h:
        return "OK", "no snapshot without the sleep watch in 24 h (11.05: " \
            "B with sleep is in 'PSM sleep (B)')"
    parts, over = [], []
    for kl in sorted(h):
        e, t = h[kl].get("pwr.e_mj"), h[kl].get("pwr.win_s")
        ref = COST_B_1101.get(kl)
        parts.append("%s/%s %.0f J / %.0f s%s" % (
            kl[0], kl[1], (e or 0) / 1000.0, t or 0,
            " (11.01: %.0f / %.0f)" % (ref[0] / 1000.0, ref[1]) if ref else ""))
        if ref and ((e is not None and e > ref[0] * COST_B_TOL)
                    or (t is not None and t > ref[1] * COST_B_TOL)):
            over.append("%s/%s" % kl)
    txt = ", ".join(parts)
    if over:
        return "WARN", "above 11.01 +10 %%: %s | %s" % (", ".join(over), txt)
    return "OK", txt


def c_fails(_):
    """ops.fails is reset by a SUCCESSFUL cycle A, not by the slot change.
    A fault = fails > 0 in a message after a successful one."""
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "telemetry" '
         'and (r._field == "ops.fails" or r._field == "conn.lat_ms")) '
         '|> pivot(rowKey: ["_time"], columnKey: ["_field"], '
         'valueColumn: "_value") '
         '|> group() |> sort(columns: ["_time"])')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    if not r:
        return "WARN", "no telemetry with ops.fails in 24 h"
    bad, maxf, prev_ok, last_t = 0, 0, False, ""
    for x in r:
        f = num(x, "ops.fails")
        maxf = max(maxf, f)
        if prev_ok and f > 0:
            bad += 1
            last_t = x.get("_time", "")
        prev_ok = bool((x.get("conn.lat_ms") or "").strip())
    if bad:
        return "WARN", ("ops.fails > 0 after a successful cycle %dx (max %d, "
                        "last %s)" % (bad, maxf, local(last_t)))
    return "OK", "reset by success (max %d in 24 h, %d messages)" % (
        maxf, len(r))


def c_label(_):
    """camped_plmn without a confirmed registration."""
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "telemetry" '
         'and r._field == "camped_plmn") '
         '|> filter(fn: (r) => not exists r.registered '
         'or r.registered != "true") |> group() |> count()')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    n = int(num(r[0])) if r else 0
    if n == 0:
        return "OK", "every network label confirmed by a registration"
    return "WARN", "%d messages labelled without a confirmed registration" % n


def _count(meas, field):
    """Points of one field in 24 h; None on a query error."""
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "%s" and r._field == "%s")'
         ' |> group() |> count()' % (meas, field))
    r, err = query(q)
    if err:
        return None
    return int(num(r[0])) if r else 0


def _values(meas, field):
    """{value: count} of a string field in 24 h; None on an error."""
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "%s" and r._field == "%s")'
         ' |> group(columns: ["_value"]) |> count(column: "_field")'
         % (meas, field))
    r, err = query(q)
    if err:
        return None
    out = {}
    for x in r:
        out[str(x.get("_value"))] = int(num(x, "_field"))
    return out


def c_fw122(_):
    """FW 12.2: a slot_close for every slot (C8), the phases of A (R6),
    DL from idle (R3), RAI (R1) and the PSM cycle (R2) of the day."""
    slots = _count("state_change", "e_state_mj")
    closes = _count("slot_close", "a_ok")
    ph = _count("telemetry", "pwr.ph.tls_mj")
    if None in (slots, closes, ph):
        return "ERROR", "query failed"
    idle = _values("telemetry", "dl.idle") or {}
    rai = _values("rai", "rai") or {}
    psm = _values("psm_cycle", "psm_cycle") or {}
    if not (closes or ph or idle or rai or psm):
        return "OK", "no FW 12.2 data in 24 h (FW < 12.2)"
    fmt = lambda d: ",".join("%s %d" % kv for kv in sorted(d.items())) \
        or "-"
    txt = ("slot_close %d / %d slots, phases in %d A, DL idle %s, RAI %s, "
           "PSM cycle %s" % (closes, slots, ph, fmt(idle), fmt(rai),
                             fmt(psm)))
    if slots and closes < slots:
        return "WARN", txt + " -- a slot without slot_close (C8)"
    return "OK", txt


def c_gnss(_):
    """GNSS once a day (11.03 keeps the last try on flash): a fix or not?"""
    q = ('from(bucket: BUCKET) |> range(start: -48h) '
         '|> filter(fn: (r) => r._measurement == "gnss" '
         'and (r._field == "geo.acc_m" '
         'or r._field == "gnss_fail.best_cn0")) '
         '|> group(columns: ["_field"]) |> count()')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    h = {x.get("_field"): int(num(x)) for x in r}
    fix, no = h.get("geo.acc_m", 0), h.get("gnss_fail.best_cn0", 0)
    if fix == 0 and no == 0:
        return "WARN", "no GNSS try in 48 h"
    if fix == 0:
        return "WARN", "%d tries, no fix (antenna / sky)" % no
    if fix + no > 4:
        return "WARN", "%d fixes, %d failures in 48 h -- more than once a " \
            "day? (restarts must not trigger GNSS)" % (fix, no)
    return "OK", "%d fixes, %d failures in 48 h" % (fix, no)


def c_hours(_):
    """WEEKLY: hours of the day covered per combo (daily cycle trap)."""
    q = ('import "date"\n'
         'from(bucket: BUCKET) |> range(start: -7d) '
         '|> filter(fn: (r) => r._measurement == "telemetry" '
         'and r._field == "seq") '
         '|> filter(fn: (r) => exists r.plmn and exists r.rat) '
         '|> map(fn: (r) => ({r with h: date.hour(t: r._time)})) '
         '|> group(columns: ["plmn", "rat", "h"]) |> count() '
         '|> group(columns: ["plmn", "rat"]) |> count()')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    if not r:
        return "WARN", "no data in 7 days"
    txt = ", ".join("%s/%s %d h" % (x.get("plmn"), x.get("rat"), int(num(x)))
                    for x in sorted(r, key=combo_key))
    low = min(int(num(x)) for x in r)
    if low < 12:
        return "WARN", "a combo covers only %d hours: %s" % (low, txt)
    return "OK", txt


def c_sleep(_):
    """11.05: the REAL sleep of mode B (sleepdet.py). Per combo the last
    verdict of 48 h. WARN: urc_only (A5, the module says PSM and the
    current did not drop), a confirmed entry more than SLEEP_ENTRY_TOL_S
    off t_release + T3324 (A3). A different IP after the wake is only
    "(new IP)" in the text: a PWRKEY wake = a new PDN (11.05c A2, K14)."""
    q = ('from(bucket: BUCKET) |> range(start: -48h) '
         '|> filter(fn: (r) => r._measurement == "snapshot" '
         'and exists r.sleep_verdict and (r._field == "sleep.t_entry_err_s" '
         'or r._field == "pwr.win_s")) '
         '|> filter(fn: (r) => exists r.plmn and exists r.rat) '
         '|> map(fn: (r) => ({_time: r._time, _field: r._field, '
         '_value: r._value, plmn: r.plmn, rat: r.rat, '
         'verdict: r.sleep_verdict, '
         'ip: if exists r["sleep.ip_same"] then r["sleep.ip_same"] '
         'else ""})) '
         '|> group() |> pivot(rowKey: ["_time", "plmn", "rat", "verdict", '
         '"ip"], columnKey: ["_field"], valueColumn: "_value") '
         '|> sort(columns: ["_time"])')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    if not r:
        return "OK", "no snapshot with a sleep verdict in 48 h (FW < 11.05?)"
    last, warn = {}, []
    for x in r:
        k = combo_key(x)
        last[k] = x
        v = x.get("verdict")
        if v == "urc_only":
            warn.append("%s/%s urc_only %s" % (k[0], k[1],
                                                local(x.get("_time", ""))))
        err_s = (x.get("sleep.t_entry_err_s") or "").strip()
        if v == "confirmed" and err_s and \
                abs(num(x, "sleep.t_entry_err_s")) > SLEEP_ENTRY_TOL_S:
            warn.append("%s/%s entry %+.0f s" % (
                k[0], k[1], num(x, "sleep.t_entry_err_s")))
    txt = ", ".join("%s/%s %s%s" % (k[0], k[1], last[k].get("verdict"),
                                    " (new IP)" if last[k].get("ip") ==
                                    "false" else "")
                    for k in sorted(last))
    if warn:
        return "WARN", "%s | %s" % ("; ".join(warn[-6:]), txt)
    return "OK", txt


def c_act_low(_):
    """11.05a ACT_LOW: the 2 s point at the end of mode C (it sleeps, PWRKEY
    wakes it). Per combo the last point of 8 days: requested -> granted
    Active and the Active MEASURED by time (PSM POWER DOWN - RRC release).
    WARN when measured and granted differ by more than ACT_LOW_TOL_S."""
    q = ('from(bucket: BUCKET) |> range(start: ' + WINDOW_C + ') '
         '|> filter(fn: (r) => r._measurement == "range_probe" '
         'and r.act_low == "true" and (r._field == "req_s" '
         'or r._field == "granted_s" or r._field == "act_meas_s")) '
         + excl_flux("range_probe") +
         '|> filter(fn: (r) => exists r.plmn and exists r.rat) '
         '|> map(fn: (r) => ({_time: r._time, _field: r._field, '
         '_value: r._value, plmn: r.plmn, rat: r.rat, '
         'why: if exists r.why then r.why else ""})) '
         '|> group() |> pivot(rowKey: ["_time", "plmn", "rat", "why"], '
         'columnKey: ["_field"], valueColumn: "_value") '
         '|> sort(columns: ["_time"])')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    if not r:
        return "OK", "no ACT_LOW point in 8 d (gate closed or FW < 11.05a)"
    last, warn = {}, []
    for x in r:
        k = combo_key(x)
        last[k] = x
        g = (x.get("granted_s") or "").strip()
        m = (x.get("act_meas_s") or "").strip()
        if g and m and abs(num(x, "act_meas_s") - num(x, "granted_s")) \
                > ACT_LOW_TOL_S:
            warn.append("%s/%s measured %.1f s vs granted %.0f s (%s)" % (
                k[0], k[1], num(x, "act_meas_s"), num(x, "granted_s"),
                local(x.get("_time", ""))))

    def one(k, x):
        g = (x.get("granted_s") or "").strip()
        m = (x.get("act_meas_s") or "").strip()
        t = "%s/%s %.0f->%s" % (k[0], k[1], num(x, "req_s"),
                                "%.0f s" % num(x, "granted_s") if g
                                else x.get("why") or "-")
        if m:
            t += " meas %.1f s" % num(x, "act_meas_s")
        if g and x.get("why"):
            t += " (%s)" % x["why"]
        return t
    txt = ", ".join(one(k, last[k]) for k in sorted(last))
    if warn:
        return "WARN", "%s | %s" % ("; ".join(warn[-4:]), txt)
    return "OK", txt


def c_gnss_leak(_):
    """11.05b A5 (pitfall 147): the GNSS engine left on after G. WARN when
    ops.gnss_leak or ops.gnss_leak2 (counters since boot; 11.05d D9: found by
    the current) grew in 24 h, or when a cycle A drew more than
    GNSS_LEAK_MA over the median of its combo (4., 16., 28. 10.: 10 cycles
    at ~105 mA against ~51 mA; cycles with G in the window are left out)."""
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "telemetry" '
         'and (r._field == "ops.gnss_leak" or r._field == "ops.gnss_leak2")) '
         '|> keep(columns: ["_time", "_field", "_value"]) |> group() '
         '|> sort(columns: ["_time"])')
    rl, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "telemetry" '
         'and r._field == "pwr.i_avg_ma") '
         '|> filter(fn: (r) => not exists r.gnss_in_window '
         'or r.gnss_in_window != "true") '
         '|> keep(columns: ["_time", "plmn", "rat", "_value"]) |> group()')
    ri, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    grew, last = 0, {}
    for f in ("ops.gnss_leak", "ops.gnss_leak2"):
        xs = [x for x in rl if (x.get("_field") or "ops.gnss_leak") == f]
        for a, b in zip(xs, xs[1:]):
            if num(b) > num(a):
                grew += int(num(b) - num(a))
        if xs:
            last[f] = int(num(xs[-1]))
    per = {}
    for x in ri:
        per.setdefault(combo_key(x), []).append(x)
    high = []
    for k, xs in per.items():
        vals = sorted(num(x) for x in xs)
        med = vals[len(vals) // 2] if vals else 0.0
        high += [(k, x) for x in xs if med and num(x) > med + GNSS_LEAK_MA]
    txt = ("leaks %d in 24 h (counters %s/%s), A cycles > median + %.0f mA: "
           "%d" % (grew, last.get("ops.gnss_leak", "-"),
                   last.get("ops.gnss_leak2", "-"), GNSS_LEAK_MA, len(high)))
    if high:
        k, x = high[-1]
        txt += " (last %s/%s %.1f mA %s)" % (k[0], k[1], num(x),
                                            local(x.get("_time", "")))
    if grew or high:
        return "WARN", txt
    return "OK", txt


def c_sas(_):
    """11.05d D3: days left of the SAS token (ops.sas_days, the first
    telemetry after a start and once a day). WARN < SAS_WARN_D, ERROR <
    SAS_ERR_D -- after it nothing gets through QMTCONN."""
    q = ('from(bucket: BUCKET) |> range(start: -3d) '
         '|> filter(fn: (r) => r._measurement == "telemetry" '
         'and r._field == "ops.sas_days") '
         '|> keep(columns: ["_time", "_value"]) |> group() '
         '|> sort(columns: ["_time"]) |> last()')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    if not r:
        return "OK", "no ops.sas_days in 3 days (FW < 11.05d)"
    d = int(num(r[-1]))
    txt = "SAS token valid %d more days (%s)" % (d, local(r[-1].get("_time",
                                                                    "")))
    if d < SAS_ERR_D:
        return "ERROR", txt + " -- renew it NOW (secrets.py)"
    if d < SAS_WARN_D:
        return "WARN", txt + " -- renew it (secrets.py, or FW 12 W9)"
    return "OK", txt


def c_mdm_rdy(_):
    """11.05d D11: the module restarted by itself (an unsolicited RDY):
    ops.mdm_rdy (since the Pico start) grew in 24 h. With the lowest vbus
    of the day (pwr.v_min) -- the brown-out hypothesis of 24. 10."""
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "telemetry" '
         'and r._field == "ops.mdm_rdy") '
         '|> keep(columns: ["_time", "_value"]) |> group() '
         '|> sort(columns: ["_time"])')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "telemetry" '
         'and r._field == "pwr.v_min") '
         '|> keep(columns: ["_time", "_value"]) |> group() |> min()')
    rv, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    vmin = ("%.2f V" % num(rv[0])) if rv else "-"
    if not r:
        return "OK", "no ops.mdm_rdy in 24 h (FW < 11.05d), v_min %s" % vmin
    grew = 0
    for a, b in zip(r, r[1:]):
        if num(b) > num(a):
            grew += int(num(b) - num(a))
    if num(r[0]) > 0 and len(r) == 1:
        grew = max(grew, int(num(r[0])))
    txt = "module restarts %d in 24 h, v_min %s" % (grew, vmin)
    if grew:
        return "WARN", txt + " (unsolicited RDY -- supply?)"
    return "OK", txt


def c_dl(_):
    """11.05d D8: the downlink test (3 C2D once an hour per combo). WARN
    when a combo completes < DL_OK_SHARE of its tests -- told apart: the
    SENDER failed (dl_tx ok=false: RPi / Azure / throttling) or the
    network (dl_tx fine, the node did not get them)."""
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "telemetry" '
         'and r._field == "dl.n_ok") '
         '|> filter(fn: (r) => exists r.plmn and exists r.rat) '
         '|> keep(columns: ["_time", "plmn", "rat", "_value"]) |> group()')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    q = ('from(bucket: BUCKET) |> range(start: -24h) '
         '|> filter(fn: (r) => r._measurement == "dl_tx" '
         'and r._field == "n" and r.ok == "false") '
         '|> keep(columns: ["_time", "why", "_value"]) |> group()')
    rt, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    if not r:
        return "OK", "no DL test in 24 h (FW < 11.05d)"
    # 12.1 D3: each test against dl_tx by dl_id (request -> next result)
    qt = ('from(bucket: BUCKET) |> range(start: -25h) '
          '|> filter(fn: (r) => r._measurement == "telemetry" and '
          '(r._field == "dl_req.id" or r._field == "dl_n_ok_join")) '
          '|> keep(columns: ["_time", "_field", "_value"]) |> group() '
          '|> sort(columns: ["_time"])').replace("dl_n_ok_join", "dl.n_ok")
    qx = ('from(bucket: BUCKET) |> range(start: -25h) '
          '|> filter(fn: (r) => r._measurement == "dl_tx" and '
          'r._field == "dl_id") '
          '|> keep(columns: ["_time", "ok", "why", "_value"]) |> group()')
    jt, e1 = query(qt)
    jx, e2 = query(qx)
    join = [] if (e1 or e2) else dl_cloud(jt, jx)
    per = {}
    for x in r:
        k = combo_key(x)
        n, ok = per.get(k, (0, 0))
        per[k] = (n + 1, ok + (1 if num(x) >= 3 else 0))
    low = [k for k, (n, ok) in per.items() if ok < DL_OK_SHARE * n]
    txt = ", ".join("%s/%s %d/%d" % (k[0], k[1], per[k][1], per[k][0])
                    for k in sorted(per))
    whys = sorted(set(x.get("why") or "?" for x in rt))
    if rt:
        txt += " | sender failed %dx (%s)" % (len(rt), ",".join(whys))
    bad = [j for j in join if j[4] != "ok"]
    if bad:
        cnt = {}
        for j in bad:
            cnt[j[4]] = cnt.get(j[4], 0) + 1
        txt += " | per test: %s (last: dl_id %s %d/3, %s)" % (
            ", ".join("%s %d" % kv for kv in sorted(cnt.items())),
            bad[-1][1], bad[-1][2], bad[-1][3])
    if low and rt:
        return "WARN", "DL below %d %% -- the SENDER failed: %s" % (
            int(DL_OK_SHARE * 100), txt)
    if low:
        return "WARN", "DL below %d %% with the sender fine (network?): %s" % (
            int(DL_OK_SHARE * 100), txt)
    if rt:
        return "WARN", "DL ok, but the sender failed: %s" % txt
    return "OK", txt


def dl_cloud(tele, dltx):
    """12.1 D3: every DL test of the node against what the bridge sent.
    tele = telemetry rows in time order with _field "dl_req.id" (the
    request) or "dl.n_ok" (its result, in the NEXT telemetry); dltx = dl_tx
    rows (_value = dl_id, tag ok, why), one per C2D attempt. -> [(time,
    dl_id, n_ok, cloud, verdict)]: cloud "sent 3/3" / "sent n/3: <why>" /
    "no_record"; verdict "network" (the hub sent 3, the node got fewer),
    "cloud" (the hub did not send 3), "ok", "no_record"."""
    sent, whys = {}, {}
    for x in dltx:
        try:
            i = int(float(x.get("_value")))
        except (TypeError, ValueError):
            continue
        if x.get("ok") == "true":
            sent[i] = sent.get(i, 0) + 1
        else:
            whys.setdefault(i, set()).add(x.get("why") or "?")
            sent.setdefault(i, 0)
    out, last = [], None
    # a result and a new request in ONE telemetry: the result first (it
    # belongs to the previous request)
    tele = sorted(tele, key=lambda r: (str(r.get("_time")),
                                       r.get("_field") != "dl.n_ok"))
    for x in tele:
        f = x.get("_field")
        try:
            v = int(float(x.get("_value")))
        except (TypeError, ValueError):
            continue
        if f == "dl_req.id":
            last = v
        elif f == "dl.n_ok" and last is not None:
            if last not in sent:
                cloud, verdict = "no_record", "no_record"
            elif sent[last] >= 3:
                cloud = "sent 3/3"
                verdict = "ok" if v >= 3 else "network"
            else:
                cloud = "sent %d/3: %s" % (sent[last], ",".join(
                    sorted(whys.get(last, ()))) or "?")
                verdict = "cloud"
            out.append((x.get("_time"), last, v, cloud, verdict))
            last = None
    return out


def c_calib(_):
    """11.05 (kap. 2.3): the board floor from AT+QPOWD. A drift (> 3 mA
    from the stored value) is NOT written until a second measurement
    agrees -- WARN, look at the board (a LED, a sensor offset)."""
    q = ('from(bucket: BUCKET) |> range(start: -8d) '
         '|> filter(fn: (r) => r._measurement == "snapshot" '
         'and r._field == "calib.hw_floor_ma") '
         '|> map(fn: (r) => ({_time: r._time, _value: r._value, '
         'drift: if exists r["calib.drift"] then r["calib.drift"] '
         'else ""})) |> group() |> sort(columns: ["_time"])')
    r, err = query(q)
    if err:
        return "ERROR", "query failed: %s" % err
    if not r:
        return "OK", "no floor calibration in 8 d (weekly; FW < 11.05?)"
    d = [x for x in r if x.get("drift") == "true"]
    x = r[-1]
    txt = "floor %.2f mA (%s), %d calibration(s) in 8 d" % (
        num(x), local(x.get("_time", "")), len(r))
    if d:
        return "WARN", "calib_drift %dx (last %s, %.2f mA) | %s" % (
            len(d), local(d[-1].get("_time", "")), num(d[-1]), txt)
    return "OK", txt


DAILY = [
    ("node alive", c_age),
    ("data complete", c_gaps),
    ("lost messages", c_dropped),
    ("combo coverage", c_combos),
    ("mode failures", c_mode_fail),
    ("revives (R1)", c_revive),
    ("restarts (R3)", c_restarts),
    ("heap after GC (R4)", c_memory),
    ("gates (M0/R8)", c_gates),
    ("acceptance 11.03", c_acceptance),
    ("PSM sleep (B)", c_sleep),
    ("ACT_LOW (C)", c_act_low),
    ("GNSS leak (A5/D9)", c_gnss_leak),
    ("SAS token (D3)", c_sas),
    ("module restarts (D11)", c_mdm_rdy),
    ("downlink (D8)", c_dl),
    ("board floor", c_calib),
    ("ops.fails", c_fails),
    ("mode B cost", c_cost_b),
    ("PSM confirmation", c_psm_confirm),
    ("eDRX", c_edrx),
    ("range summary (M5)", c_summary),
    ("mode C reg_timeout", c_reg_timeout),
    ("crash (S3)", c_crash),
    ("psm_entered (S6)", c_psm_entered),
    ("exclusions (T2)", c_exclusions),
    ("RAT availability (B4)", c_rat_avail),
    ("network label", c_label),
    ("FW 12.2 measurements", c_fw122),
    ("GNSS", c_gnss),
]
WEEKLY = [("hours of day", c_hours)]


def run_checks(checks, quiet):
    """All checks of the current device -> (WARNs, ERRORs), printed."""
    score = {"OK": 0, "WARN": 0, "ERROR": 0}
    for name, fn in checks:
        try:
            state, text = fn(None)
        except Exception as e:                         # a check must not
            state, text = "ERROR", "check crashed: %r" % e   # stop the run
        score[state] = score.get(state, 0) + 1
        if not (quiet and state == "OK"):
            print("  %-6s %-20s %s" % (state, name, text))
    print("=" * 70)
    print("OK %d, WARN %d, ERROR %d" % (score["OK"], score["WARN"],
                                        score["ERROR"]))
    return score["WARN"], score["ERROR"]


def main(argv):
    if not TOKEN:
        print("ERROR: INFLUX_TOKEN is not set (set -a; . ./.env)")
        return 2
    quiet = "--tiche" in argv or "--quiet" in argv
    weekly = "--tydenni" in argv or "--weekly" in argv
    checks = list(DAILY) + (list(WEEKLY) if weekly else [])
    warn = err = 0
    if "--device" in argv:
        i = argv.index("--device") + 1
        if i >= len(argv) or not re.match(r"^[A-Za-z0-9._:-]+$", argv[i]):
            print("ERROR: --device needs the device ID")
            return 2
        devs = [argv[i]]
    else:
        DEVICE[0] = None
        devs, e = devices()
        if e:
            print("  %-6s %-20s %s" % ("ERROR", "devices", e))
            err += 1
    for dev in devs:
        DEVICE[0] = dev
        print("DAILY CHECK  %s  bucket %s  device %s"
              % (time.strftime("%Y-%m-%d %H:%M"), BUCKET, dev))
        print("=" * 70)
        w, e = run_checks(checks, quiet)
        warn, err = warn + w, err + e
    DEVICE[0] = DEVICE_KIT
    return 2 if err else (1 if warn else 0)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
