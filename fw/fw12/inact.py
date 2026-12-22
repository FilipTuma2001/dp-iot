# inact.py -- the inactivity timer measurement (shared by B and P).
# Role: one measurement by MQTT (connect -> close -> the RRC release) or by
#   ping (idle -> AT+QPING -> the release); the summary of samples (median
#   from the clean ones, all samples kept).
# Does not: decide how many samples (mode_p) or send.
# Public: inact_primary, inact_measure, inact_stats; INACT_TRIGGER,
#   INACT_PING_HOST.
# Called by: mode_b, mode_p; rescue, rotation (INACT_PING_HOST).
from report import DEVICE_ID, USERNAME
from secrets import HUB, SAS_TOKEN
from util import median


# ---- inactivity timer ------------------------------------------------------
# "ping" | "mqtt" | "both". An MQTT teardown has no clear end, a ping has.
# Values of both methods are NOT comparable -> timers.trigger in payload.
INACT_TRIGGER = "ping"
INACT_PING_HOST = "8.8.8.8"
INACT_PING_TIMEOUT_S = 32
INACT_PING_COUNT = 1
INACT_TIMEOUT_S = 90
INACT_IDLE_WAIT_S = 60


# =========================================================================
#  HELPER MEASUREMENTS
# =========================================================================
def inact_primary():
    return "mqtt" if INACT_TRIGGER == "mqtt" else "ping"


def inact_measure(modem, method, conn_out=None):
    """One inactivity timer measurement. Returns (s or None, events, why)."""
    if method == "mqtt":
        conn = modem.mqtt_connect(HUB, DEVICE_ID, USERNAME, SAS_TOKEN)
        if conn is None:
            return None, 0, "mqtt_failed"
        if conn_out is not None:
            conn_out.update(conn)
        t_close = modem.mqtt_close()
        t, ev = modem.wait_rrc_release(INACT_TIMEOUT_S, t0=t_close)
        return t, ev, "ok" if t is not None else "no_rrc_release"
    return modem.ping_inactivity(INACT_PING_HOST, INACT_TIMEOUT_S,
                                 INACT_PING_TIMEOUT_S, INACT_PING_COUNT,
                                 idle_wait_s=INACT_IDLE_WAIT_S)


def inact_stats(vals, evs):
    """Inactivity summary; median only from CLEAN samples (rrc_events 1).
    All samples are kept in `samples` so the decision can be checked."""
    out = {"n": len(vals), "clean": sum([1 for e in evs if e == 1])}
    if not vals:
        return out
    clean = [v for v, e in zip(vals, evs) if e == 1]
    base = clean or vals
    out["median_s"] = round(median(base), 2)
    out["min_s"] = min(base)
    out["max_s"] = max(base)
    out["spread_s"] = round(max(base) - min(base), 2)
    out["samples"] = ",".join(["%.2f" % v for v in vals])
    return out
