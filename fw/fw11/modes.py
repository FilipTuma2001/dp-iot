# modes.py (FW 11) -- measuring modes. Each measures EXACTLY ONE combo.
#
# HARD RULE: a mode never changes network or technology; only
# main.py -> modem.enter_state() does. Hence for every message:
#   A) PLMN and RAT are READ FROM THE MODULE right before writing;
#   B) a difference from the intent goes to data as plmn_expected.
# Measurement safety switches stay HERE next to the code they guard.

import gc
import json
import time
from array import array

import config as cfg
import health
import sleepdet
import store
import util
from bg95 import (ACT_FLOOR_S, ACT_LOW_REQ, ACT_MIN_CONFIRM, ACT_MIN_REQ,
                  EDRX_CONFIRM, EDRX_EDGE, PSM_ACT_EDGE, PSM_DROP_MA,
                  PSM_TAU_EDGE, PSM_TIMER_MIN_ACT_S,
                  PTW_CONFIRM, PTW_EDGE, QMTPUB_MAX_B, T3324_UNITS,
                  T3412_UNITS, TAU_FALLBACK_CEIL_S, TAU_MAX_CEIL_S,
                  TAU_MAX_CONFIRM, TAU_MAX_FALLBACK,
                  TAU_MAX_START, clamp_of, dec_timer, edrx_seconds,
                  enc_exact, enc_timer, next_tau_above, prev_act_below,
                  prev_tau_below, psm_timer_of, psm_why, ptw_seconds,
                  tau_encodable)
from secrets import HUB, SAS_TOKEN
from secrets import DEVICE_ID as SEC_DEVICE_ID
from util import (age_s, crumb, log, median, mem_free_gc, now_epoch,
                  now_iso, tick)

FW_VER = "11.05e"

# One message must fit ONE AT+QMTPUB input (4096 B, MQTT AN 3.2.8). The
# black-box tails are cut first to stay under this budget (U2).
MSG_BUDGET_B = 3900
DEVICE_ID = cfg.DEVICE_ID or SEC_DEVICE_ID
USERNAME = HUB + "/" + DEVICE_ID + "/?api-version=2021-04-12"
TOPIC = "devices/" + DEVICE_ID + "/messages/events/"

CA_LOCAL = "digicert_g2.pem"
CA_UFS = "digicert_g2.pem"

SAMPLE_HZ = 10                # current sampling between cycles
MIN_WINDOW_S = 60             # a shorter window is degenerate, not sent

# 11.05d D4: no expected VF CZ values any more (EXPECTED, the deltas and
# the period checks against them are gone -- abroad they were noise; the
# paging period is measured without a prior: sleepdet.idle_period, D5)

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
# Margin for the rest of the sequence (CPSMS=0 with read-back, CFUN=0).
PSM_ACT_MARGIN_S = 20
PSM_RETRIES = 1               # retry ONLY on why == "reg_timeout"
PROBE_REG_TIMEOUT_S = 180

# A granted Active below this ends the PSM phase on the combo (the decision
# is on the GRANTED value). Derived, not typed: two numbers drift apart.
MIN_GRANTED_ACT_S = PSM_REG_TIMEOUT_S + PSM_ACT_MARGIN_S

# ---- mode B: REAL PSM sleep (11.05, SPEC_fw1105 kap. 2-3) ----------------
# The RRC release must come within REL_WAIT_S of the registration (the
# inactivity timer: 4-21 s measured); a granted Active above SLEEP_MAX_ACT_S
# is not watched in B (B requests 120 s). The board floor: AT+QPOWD, the
# first CALIB_SETTLE_S are the switch-off transient, then CALIB_WATCH_S.
REL_WAIT_S = 90
SLEEP_MAX_ACT_S = 600
# 11.05d D16: the diagnostics of a "none" verdict (29. 10. TMCZ NB: the
# release, +QPSMTIMER 4200/120, no PSM POWER DOWN, 47.2 mA for 270 s)
URC_LOG_N = 16                # URCs of the watch with their times
URC_LOG_B = 300
SPIKES_N = 10                 # current spikes after the expected entry
DIAG_NONE_B = 260             # QPSMS? CPSMS? CEREG? QCSCON? QENG raw
DIAG_NONE_ONE_B = 80
CALIB_SETTLE_S = 3
CALIB_WATCH_S = 20
EDRX_WATCH_MAX_S = 600

# Modes C/P only (author 25. 9.: mode B stays a simple check by AT+QPSMS?):
# after registration LISTEN (no AT) for +QPSMTIMER, the third confirmation
# of the granted timers. bg95 caps the wait at granted Active - 30 s and
# skips it below PSM_TIMER_MIN_ACT_S. The warm-up point does not wait.
PSM_TIMER_WAIT_S = 40

# ---- mode C: range ladders (M0-M4) ---------------------------------------
# config.MEASURE_LEVEL: "full" = everything behind the gates, "stable" =
# gates closed (TAU max <= 12.9 d, no Active 30 s).
PROBE_SWEEP_ACT_S = 120       # Active of the TAU-min ladder (safe window)
# TAU of the Active-30 round: had the module slept after all, it wakes
# within hours, not days.
ACT_MIN_TAU_FILL_S = REQ_TAU_S
# Window to sleep = inactivity + 30 s (TMCZ NB-IoT: 3 + 30 s); 25 s of
# registration + CPSMS=0 + CFUN=0 (~5 s) fits.
PSM_REG_TIMEOUT_ACT30_S = 25
# Points per phase: one phase running out must not steal from the next.
# A retry of a reg_timeout point is not counted. Active max rides on the
# TAU-max ladder, so BUDGET_ACT is the Active-30 round only. A default
# answer costs a bisection: <= 8 points below 12.9 d (157 encodable values),
# <= 6 between 9 h and 27 d (53 values) -- 2 + 8 and 3 + 6 fit.
BUDGET_TAU_MIN = 12
BUDGET_TAU_MAX = 10
BUDGET_ACT = 2
BUDGET_EDRX = 4
# ACT_LOW (11.05a): the network's real minimum Active Time -- T3324 2 s
# (bg95.ACT_LOW_REQ), the LAST point of C. Its window to sleep (inactivity
# + 2 s: TMCZ NB 5.7 s, VF Cat-M 7 s) is shorter than any close (CPSMS=0 +
# CFUN=0 ~5 s + a late registration, S6), so it does NOT race: the point
# SLEEPS on purpose and PWRKEY wakes it (the path of B). TAU as Active-30.
ACT_LOW_REQ_S = 2
ACT_LOW_SLACK_S = 30          # watch limit = inactivity + granted + this
# inactivity when C runs without P -- 11.05d D4: 65 s (the max of CZ is
# 20.9 s, a network with 30-60 s abroad would lose the point; the longer
# watch only reads the UART)
ACT_LOW_INACT_S = 65
# a granted Active this long leaves the 11.04 close a safe window: no sleep
ACT_LOW_WATCH_MAX_S = MIN_GRANTED_ACT_S
ACT_LOW_QUIET_N = 30          # S6 current evidence: 3 s of samples (10 Hz)
# stops of the series after which ACT_LOW is not run (safety, not answers)
ACT_LOW_STOPS = ("psm_disable_failed", "edrx_disable_failed", "plmn_drift")
# 11.05b A4: a reg_timeout is retried after a pause, not at once (6. 10.
# TMCZ NB: 7 of 23 in one cluster, CEREG 0 / QCSQ NOSERVICE / QENG SEARCH =
# the module had no service, not an answer to the value); after every
# REG_BURST_N-th reg_timeout of a run a longer pause before the next try.
REG_RETRY_PAUSE_S = 60
REG_BURST_PAUSE_S = 120
REG_BURST_N = 3
# what the pauses add to a run of C in the P estimate (one cluster of 3:
# 2 retries + 1 burst pause)
C_REG_PAUSE_BUDGET_S = 2 * REG_RETRY_PAUSE_S + REG_BURST_PAUSE_S
# 11.05b A1: the sources that make a PSM value a NETWORK answer (QPSMS?
# values, +QPSMTIMER) -- only these enter the ranges of the summary
GRANT_OK_SRC = ("qpsms", "urc")
# Warm-up point: the first cfun_cycle of a series was unreliable 4 times.
PROBE_WARMUP = True
PROBE_PSM_RATS = ("nbiot", "catm")
PROBE_EDRX_RATS = ("nbiot", "catm")

# Does act_short also end the eDRX phase? No: act_short is a finding about
# the network, not a firmware fault (psm_disable_failed still stops all).
PSM_ACT_SHORT_STOPS_EDRX = False

# ---- mode P: profile -------------------------------------------------------
# One sample cannot reveal an outlier (21. 8.: 56.3 s instead of 20 s).
INACT_SAMPLES = 5

# ---- inactivity timer ------------------------------------------------------
# "ping" | "mqtt" | "both". An MQTT teardown has no clear end, a ping has.
# Values of both methods are NOT comparable -> timers.trigger in payload.
INACT_TRIGGER = "ping"
INACT_PING_HOST = "8.8.8.8"
INACT_PING_TIMEOUT_S = 32
INACT_PING_COUNT = 1
INACT_TIMEOUT_S = 90
INACT_IDLE_WAIT_S = 60

# ---- GNSS -----------------------------------------------------------------
# GNSS SPOILS ENERGY MEASUREMENTS (tens of mA) -- own mode G, own window.
GNSS_FIX_TIMEOUT_S = 120
GNSS_CONFIG = None
# BG95 cannot run WWAN and GNSS together; on NB-IoT no fix comes (shared Rx
# chain). Mode G is planned into a Cat-M slot; elsewhere straight to API.
GNSS_RATS = ("catm",)
XTRA_ENABLED = True
XTRA_RATS = ("catm",)
XTRA_FILE_SIZE = None
XTRA_MIN_VALID_MIN = 60
XTRA_DL_TIMEOUT_S = 45
# 11.05b A5: after a G with an XTRA that is not valid, AT+QGPS? once more
# this long after QGPSEND (behind the module's own 35 s XTRA timer; 4. 10.
# it downloaded XTRA after our QGPSEND and started the engine by itself)
GNSS_LATE_CHECK_S = 60
GNSS_WEAK_SATS = 5            # a fix from fewer satellites is "fix_weak"


# Last position; try_t, t and fix are mirrored in health.json (mode G stays
# once a day across restarts, gnss_restore()).
GNSS_STATE = {"fix": None, "t": 0, "try_t": 0, "in_window": False,
              "e_mj": 0.0, "fail": None, "fails": 0, "xtra_min": None,
              # 11.05b A5: engines found ON outside G (since boot), the
              # ticks of the last QGPSEND of G
              "leaks": 0, "off_t": None,
              # 11.05d D1: the cell of the fix, the TAC per combo seen since
              # (adopted on the first visit), the move found, the G of it
              "cell": None, "cells": {}, "moved": None, "reloc_g": False,
              # D9: leaks found by the CURRENT (AT+QGPS? said 0)
              "leaks2": 0}

# 11.05d D1: a new place = no old position in the data. The TAC differs per
# operator AND RAT at one place (28. 10.: TMCZ NB, TMCZ Cat-M and VF NB
# all differ) -> compared per COMBO; the MCC of any combo. A fix not confirmed
# by the cell (no TAC known) goes out at most GNSS_BLOCK_MAX_AGE_S old.
GNSS_BLOCK_MAX_AGE_S = 6 * 3600
GNSS_RELOC_MIN_S = 2 * 3600   # a move -> G, not sooner than this after the last
# 11.05d D9: after G on TMCZ Cat-M the current stayed +54 mA (4., 16., 28.
# 10.) while AT+QGPS? said 0 -- the CURRENT decides
GNSS_LEAK_MA = 20.0           # idle / A window above the combo reference
GNSS_LEAK_WATCH_S = 60        # passive idle median after G
GNSS_LEAK_RECHECK_S = 30      # after each remedy step
A_REF_N = 5                   # A windows per combo kept for the reference
A_REF_MIN_MA = 25.0           # below = no awake module (an empty window)
A_REF = {}                    # combo -> recent i_avg_ma of clean A windows
GLEAK_DIAG_B = 200
GLEAK_DIAG = ("AT+QGPS?", 'AT+QGPSCFG="priority"', 'AT+QGPSCFG="autogps"',
              'AT+QGPSCFG="xtra_info"', "AT+QGPSXTRADATA?",
              "AT+QGPSXTRATIME?", "AT+CEREG?", "AT+QCSCON?")
# 11.05d D19: counters that are 0 in 100 % of the data go only when != 0,
# all of them once an hour (the RPi reads a missing one as 0)
OPS_FULL_S = 3600
SAS_CHECK_S = 24 * 3600       # D3: ops.sas_days once a day
QCSQ_TRIES = 3                # D17


# =========================================================================
#  SENDING
# =========================================================================
def fit_payload(msg):
    """JSON of msg within MSG_BUDGET_B (U2). Only the black-box tails are
    cut (diagnostics; the measurement is the rest). Returns the string --
    still too big means publish() refuses it as too_big."""
    s = json.dumps(msg)
    if len(s) <= MSG_BUDGET_B:
        return s
    holders = [msg]
    if isinstance(msg.get("ops"), dict):
        holders.append(msg["ops"])
    for keep in (300, 100, 0):
        for h in holders:
            if isinstance(h.get("bb_tail"), str):
                h["bb_tail"] = h["bb_tail"][-keep:] if keep else ""
        s = json.dumps(msg)
        if len(s) <= MSG_BUDGET_B:
            break
    return s


def msg_type(payload):
    """The "type" of a JSON payload without parsing it (logs, reports)."""
    i = payload.find('"type"')
    if i < 0:
        return "?"
    j = payload.find('"', payload.find(":", i) + 1)
    k = payload.find('"', j + 1)
    return payload[j + 1:k] if 0 <= j < k else "?"


class Sender:
    """MQTT publish + store & forward + counters (holds msg_id). Every
    publish is logged with its size and times (R14); a message that cannot
    fit one AT+QMTPUB (4096 B) is reported, never stored or retried (U2)."""

    def __init__(self, modem):
        self.modem = modem
        self.msg_id = 1
        self.sent = 0
        self.failed = 0
        self.batches = 0              # batches of this boot (bid, S2)
        self.ctx = None               # main.py: boots / seq for the bid

    def _next_id(self):
        self.msg_id = self.msg_id % 65535 + 1

    def _ok(self, plmn):
        """Data went through -- the only moment a network counts as working
        (registered and usable differ on roaming)."""
        self.sent += 1
        store.health_ok_publish()
        store.plmn_good_save(plmn)

    def _pub(self, payload, tag, i=1, n=1):
        """One publish + one log line. Returns (latency or None, why)."""
        t0 = time.ticks_ms()
        lat = self.modem.publish(self.msg_id, TOPIC, payload)
        lp = getattr(self.modem, "last_pub", None) or {}
        why = "ok" if lat is not None else lp.get("why", "failed")
        if lat is not None:
            self._next_id()
        log("tx %d/%d %s %d B -> %s (%d ms: prompt %s, write %s, result %s)"
            % (i, n, msg_type(payload), len(payload), why,
               time.ticks_diff(time.ticks_ms(), t0), lp.get("prompt_ms", "-"),
               lp.get("write_ms", "-"), lp.get("result_ms", "-")))
        return lat, why

    def _too_big_msg(self, payload, tag, plmn=None):
        return json.dumps(fail_msg(tag, {"plmn": plmn}, "msg_too_big",
                                   {"msg_type": msg_type(payload),
                                    "size_b": len(payload)}))

    def _keep(self, payload, tag, plmn=None):
        """Store for later -- unless it can never be sent (then its small
        report is stored instead)."""
        if len(payload) > QMTPUB_MAX_B:
            log("!! %s: %s of %d B can never be sent -- not stored"
                % (tag, msg_type(payload), len(payload)))
            payload = self._too_big_msg(payload, tag, plmn)
        store.pending_append(payload)

    def _failed(self, payload, why, tag, plmn=None, probe=False):
        """A publish failed: too big -> report it now (the connection is
        up); otherwise pending (not for probe messages)."""
        if why in ("too_big", "bad_bytes"):
            rep = self._too_big_msg(payload, tag, plmn)
            if self._pub(rep, tag)[0] is None:
                store.pending_append(rep)
            return
        if not probe:
            store.pending_append(payload)

    def flush(self):
        """Send stored messages line by line, unsent go straight to .tmp
        (loading 200 messages at once would exhaust the heap). A line that
        can never be sent is reported and dropped (11.03 stored them)."""
        try:
            src = open(store.PENDING_FILE)
        except Exception:
            return 0
        tmp = store.PENDING_FILE + ".tmp"
        sent, kept = 0, 0
        try:
            with open(tmp, "w") as dst:
                for ln in src:
                    line = ln.strip()
                    if not line:
                        continue
                    lat, why = self._pub(line, "F")
                    if lat is not None:
                        sent += 1
                    elif why in ("too_big", "bad_bytes"):
                        rep = self._too_big_msg(line, "F")
                        if self._pub(rep, "F")[0] is None:
                            dst.write(rep + "\n")
                            kept += 1
                    else:
                        dst.write(line + "\n")
                        kept += 1
        except Exception as e:
            log("flush failed:", e)        # the original stays untouched
            return sent
        finally:
            src.close()
        from util import remove, replace_file
        if kept:
            replace_file(tmp, store.PENDING_FILE)
        else:
            remove(tmp)
            remove(store.PENDING_FILE)
        return sent

    def send(self, msg, tag, conn=None, flush=True, plmn=None, probe=False,
             hold=None):
        """Message (dict or str) out. Returns (ok, info). On failure it goes
        to pending. probe=True = a data-path test (rescue): NOT stored.
        11.05d D6/D8: hold() runs right after a PUBACK, BEFORE the close
        (the connection and the RRC are still up); it never breaks the
        send."""
        payload = msg if isinstance(msg, str) else fit_payload(msg)
        if plmn is None and isinstance(msg, dict):
            plmn = msg.get("plmn")
        if conn is None:
            conn = self.modem.mqtt_connect(HUB, DEVICE_ID, USERNAME, SAS_TOKEN)
        if conn is None:
            if probe:
                return False, None
            log("%s: MQTT unavailable -> store&forward" % tag)
            self._keep(payload, tag, plmn)
            self.failed += 1
            return False, None
        flushed = 0
        if flush:
            flushed = self.flush()
        lat, why = self._pub(payload, tag)
        self.last_why = None if lat is not None else why     # 11.05e O1
        if lat is None:
            self._failed(payload, why, tag, plmn, probe)
            self.failed += 1
            ok = False
        else:
            ok = True
            self._ok(plmn)
            if hold is not None:
                try:
                    hold()
                except Exception as e:
                    log("%s: after the PUBACK: %r" % (tag, e))
        self.modem.mqtt_close()
        info = {"lat_ms": lat, "flushed": flushed}
        info.update(conn)
        return ok, info

    def send_batch(self, msgs, tag, plmn=None):
        """Several messages over ONE connection (a TLS handshake each would
        double the cost). Returns the number sent. Logged step by step
        (R14): the watchdog resets of 26. 9. 17:33 and 29. 9. 10:30/10:44
        happened in this phase.

        S2 (11.04): the whole batch goes to pending.jsonl FIRST, every
        message with bid (boot-seq-n of this batch) and bi (index); what
        was published is removed at the end in one rewrite. A crash
        anywhere only delays the results (flush() in cycle A sends them);
        a duplicate (published, crash before the rewrite) is dropped by
        the bridge on (bid, bi)."""
        t0 = time.ticks_ms()
        self.batches += 1
        c = self.ctx or {}
        bid = "%s-%s-%d" % (c.get("boots", 0), c.get("seq", 0), self.batches)
        payloads, big = [], []
        for i, m in enumerate(msgs):
            if isinstance(m, dict):
                m["bid"], m["bi"] = bid, i
            p = m if isinstance(m, str) else fit_payload(m)
            if len(p) > QMTPUB_MAX_B:
                # never sendable (U2): its small report takes the place
                log("!! %s: %s of %d B can never be sent -- reported instead"
                    % (tag, msg_type(p), len(p)))
                p = self._too_big_msg(p, tag, plmn)
                big.append(i)
            payloads.append(p)
        n = len(payloads)
        log("%s: sending %d messages (%s B), batch %s"
            % (tag, n, "+".join([str(len(p)) for p in payloads]), bid))
        crumb("batch_start", n)
        queued = store.pending_add_batch(payloads)
        if not queued:
            log("!! %s: batch NOT queued first -- a crash would lose it" % tag)
        crumb("batch_connect", n)
        conn = self.modem.mqtt_connect(HUB, DEVICE_ID, USERNAME, SAS_TOKEN)
        if conn is None:
            log("%s: MQTT unavailable -> %d messages wait in pending"
                % (tag, n))
            if not queued:
                for p in payloads:
                    self._keep(p, tag, plmn)
            self.failed += 1
            return 0
        log("%s: MQTT up (tls %s s, mqtt %s s)"
            % (tag, conn.get("t_tls_s"), conn.get("t_mqtt_s")))
        done, sent = [], 0
        for i, p in enumerate(payloads):
            crumb("batch_pub", ((i + 1) << 8) | (n & 0xFF))
            lat, why = self._pub(p, tag, i + 1, n)
            if lat is not None:
                done.append(p)
                sent += 0 if i in big else 1    # a report is not the message
            elif not queued:
                self._failed(p, why, tag, plmn)
        crumb("batch_close", len(done))
        self.modem.mqtt_close()
        if queued and done:
            store.pending_remove(done)
        if done:
            self._ok(plmn)
        log("%s: batch done, %d of %d sent in %d ms%s"
            % (tag, sent, n, time.ticks_diff(time.ticks_ms(), t0),
               "" if len(done) == n or not queued else
               ", %d wait in pending" % (n - len(done))))
        return sent


# =========================================================================
#  LABELS: what is really measured
# =========================================================================
def label_msg(modem, slot, msg, net=None):
    """Read the real network from the module and label the message.
    Returns the net dict. LABEL ONLY WITH A CONFIRMED REGISTRATION
    (pitfall 76): otherwise "unknown" and the cell goes to camped_plmn.
    Read AT THE MOMENT of measuring, not at the end of the mode."""
    if net is None:
        net = modem.net_info()
    plmn = net.get("oper") or "unknown"
    rat = net.get("rat") or slot["rat"]
    msg["plmn"] = plmn
    msg["rat"] = rat
    msg["registered"] = bool(net.get("registered"))     # bool -> tag
    if net.get("camped_plmn"):
        msg["camped_plmn"] = net["camped_plmn"]
        if net.get("camped_earfcn") is not None:
            msg["camped_earfcn"] = net["camped_earfcn"]
        log("!! label NOT filled: camped on %s (EARFCN %s), registration "
            "not confirmed" % (net["camped_plmn"], net.get("camped_earfcn")))
    if slot.get("plmn") and plmn != slot["plmn"]:
        msg["plmn_expected"] = slot["plmn"]
        if plmn == "unknown":
            log("!! registration not confirmed -- slot is %s, label unknown"
                % slot["plmn"])
        else:
            log("!! FINDING: measuring on %s, but the slot is %s"
                % (plmn, slot["plmn"]))
    if slot.get("rat") and rat != slot["rat"]:
        msg["rat_expected"] = slot["rat"]
    if plmn != "unknown":
        msg["rat_in_table"] = rat in cfg.plmn_rats(plmn)
    return net


def base_msg(slot, typ):
    """Skeleton of every message; ops.fw is mandatory (tag fw). 11.05d D2:
    ops.site (tag site) -- where it was measured."""
    return {"type": typ, "ts": now_iso(),
            "ops": {"fw": FW_VER, "site": store.site()},
            "slot": slot.get("idx", 0)}


def sas_days(token=None, now=None):
    """D3: days until the SAS token expires (its se=<epoch>), or None
    (no se, clock not set). The token itself never goes anywhere."""
    tok = SAS_TOKEN if token is None else token
    now = now_epoch() if now is None else now
    if not util.epoch_valid(now):
        return None
    for part in (tok or "").replace(" ", "&").split("&"):
        if part.startswith("se="):
            try:
                return int((int(part[3:]) - now) // 86400)
            except ValueError:
                return None
    return None


def fail_msg(mode, slot, why, extra=None):
    """A mode crashed or did not finish. ALWAYS sent -- otherwise a crashed
    mode looks like a mode that was never planned."""
    m = base_msg(slot, "mode_fail")
    m["mode"] = mode
    m["why"] = str(why)[:120]
    m["plmn"] = slot.get("plmn") or "unknown"
    m["rat"] = slot.get("rat") or "unknown"
    if extra:
        m.update(extra)
    if isinstance(why, MemoryError):
        # D10 (W12 bod 3): the sum AND the largest block at the failure
        m["mem_free"] = util.mem_free()
        m["mem_max_blk"] = util.mem_max_blk()
    if m["why"] in BB_WHYS:
        m["bb_tail"] = store.bb_tail(700)   # what the module did before (R2)
    return m


BB_WHYS = ("psm_disable_failed", "edrx_disable_failed", "no_reg",
           "restore_failed")


REVIVE_KEYS = ("why", "ok", "level", "saw_rdy", "cops_kind",
               "cpsms_mode_after", "t_answer_s", "t_revive_s", "i_before_ma",
               "i_max_before_ma", "quiet_before", "pulse_ms", "pulse_valid",
               "reset_ms", "reset_valid", "esc_ok", "stop", "was", "was_by")


def revive_msgs(ctx, slot):
    """Turn unreported modem.revive_log entries into "revive" messages and
    persist the evidence: store.revive_mark(); a level-2 answer after a
    VALID pulse is the proof behind pwrkey_wake (gate M0)."""
    modem = ctx["modem"]
    log_ = getattr(modem, "revive_log", None)
    if not log_:
        return []
    out = []
    while log_:
        rv = log_.pop(0)
        m = base_msg(slot or {}, "revive")
        m["plmn"] = (slot or {}).get("plmn") or "unknown"
        m["rat"] = (slot or {}).get("rat") or "unknown"
        for k in REVIVE_KEYS:
            if rv.get(k) is not None:
                m[k] = rv[k]
        m["bb_tail"] = store.bb_tail(700)    # revive lines are in it (R2)
        store.revive_mark(rv.get("level"))
        ctx["revives"] = ctx.get("revives", 0) + 1
        if rv.get("ok") and rv.get("level") == 2 and rv.get("pulse_valid"):
            store.pwrkey_wake_mark()
        out.append(m)
    return out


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


def data_delta(tx0, rx0, tx1, rx1):
    """AT+QGDCNT difference; {} = not measured (a negative one = restart)."""
    if tx0 is None or rx0 is None or tx1 is None or rx1 is None:
        return {}
    dtx, drx = tx1 - tx0, rx1 - rx0
    if dtx < 0 or drx < 0:
        return {}
    return {"tx_b": dtx, "rx_b": drx}


# =========================================================================
#  MODE A -- telemetry. THE DEFAULT ACTIVITY.
# =========================================================================
def _log_bb(*a):
    """11.05e O1: a line of a failed cycle A into the black box too."""
    util.BB_FORCE[0] += 1
    try:
        log(*a)
    finally:
        util.BB_FORCE[0] -= 1


def _combo_of(slot):
    return "%s/%s" % (slot.get("plmn"), slot.get("rat"))


def _fail_why(ctx, slot, conn, modem):
    """O1: the reason for this message -- the connect of THIS cycle failed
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
    """O1 / O2: a failed cycle A -- the series on this combo grows."""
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
    """11.05e O2: after the 2nd failed cycle A in a row on the same combo,
    BEFORE the next try: revive("a_fail") (level 0: Esc + AT) and the SSL /
    MQTT settings again -- 1. 11. a series lasted until the rescue an hour
    later, and REVIVE level 0 cured it at once (pitfall 159). At most once
    per series; counted in ops.revives."""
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


def cycle_a(ctx, slot, prev):
    """Returns (ok, prev); ok=None for a skipped cycle.

    prev carries this cycle's radio metrics into the NEXT message (a
    message cannot contain its own latency, energy or data volume).
    seq is assigned only here, after the window check: a skipped cycle
    uses no number."""
    modem, meter, bme, tx = ctx["modem"], ctx["meter"], ctx["bme"], ctx["tx"]
    pwr = meter.stats()
    if pwr["win_s"] < MIN_WINDOW_S:
        # ok=None = NOTHING LEARNED: must neither raise nor reset counters
        log("A: window %.1f s -- cycle skipped" % pwr["win_s"])
        meter.reset()
        return None, {}
    meter.reset()
    ctx["seq"] += 1
    store.seq_save(ctx["seq"])          # reserve BEFORE sending (gap > dup)
    ar = getattr(modem, "after_rdy", None)
    if ar is not None:
        ar()                            # D11: a restart since -> init first
    _a_fail_recover(ctx, slot)          # 11.05e O2
    health.drain_late(modem)            # D8: +QMTRECV outside a window
    t, p, h = bme.read()
    net = modem.net_info()
    # 11.05b A5 (pitfall 147): the GNSS engine must be off outside G -- 4. 10.
    # it ran 1.7 h after G (+57 mA); AT+QGPS? costs ~0.1 s
    leak = modem.gnss_state() == 1
    if leak:
        o = modem.gnss_off()
        GNSS_STATE["leaks"] += 1
        log("A: !! GNSS engine ON outside G -> QGPSEND (off %s), leak %d"
            % (o.get("off_ok"), GNSS_STATE["leaks"]))
    combo = "%s/%s" % (net.get("oper") or slot.get("plmn"),
                       net.get("rat") or slot.get("rat"))
    # D9: an A window far above the combo's reference while AT+QGPS? says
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
    # 11.05b A6: the RRC state right before the TX, the release after the
    # previous one (booked by every read, main.service_urc in the idle loop)
    rrc_pre = modem.rrc_state()
    rel, t_end = modem.rrc_rel_at, prev.get("t_tx_end")

    pwr.update(prev.get("tx", {}))
    e_tx0, t_tx0 = meter.e_mj, time.ticks_ms()
    d_tx0, d_rx0 = modem.data_counter()
    conn = modem.mqtt_connect(HUB, DEVICE_ID, USERNAME, SAS_TOKEN)
    # D6/D8: once an hour per combo, right after the PUBACK (hold below)
    hz = conn is not None and health.due(combo)
    dl = None
    if hz:
        try:
            dl = health.dl_start(modem, ctx["seq"], DEVICE_ID)
        except Exception as e:          # never the telemetry for it
            log("A: DL start failed: %r" % (e,))
    pend = store.pending_count()
    flushed = 0
    if conn:
        flushed = tx.flush()
    c = {}
    if conn:
        c.update(conn)
    if prev.get("lat_ms") is not None:
        c["lat_ms"] = prev["lat_ms"]
    if rrc_pre:
        c["rrc_pre"] = rrc_pre          # D19: 1 is the finding, 0 the rule
    if rel is not None and t_end is not None \
            and time.ticks_diff(rel, t_end) >= 0:
        c["t_rel_s"] = round(time.ticks_diff(rel, t_end) / 1000.0, 1)

    msg = base_msg(slot, "telemetry")
    msg["seq"] = ctx["seq"]
    msg["env"] = {"t_c": round(t, 2), "p_hpa": round(p, 2),
                  "rh_pct": round(h, 1)}
    msg["pwr"] = pwr
    msg["net"] = net
    ops = msg["ops"]
    ops.update({"boot": ctx["boots"], "up_s": time.ticks_ms() // 1000,
                "rescue": ctx.get("rescue", 0),
                "mem_free_gc": mem_free_gc(),
                "mem_max_blk": util.mem_max_blk(),          # D10
                "revives": ctx.get("revives", 0),
                "pwrkey_wake": store.pwrkey_wake_ok()})
    # D19: the counters only when != 0, all of them once an hour
    now_t = time.ticks_ms()
    full = ctx.get("ops_full") is None or \
        time.ticks_diff(now_t, ctx["ops_full"]) >= OPS_FULL_S * 1000
    if full:
        ctx["ops_full"] = now_t
    for k, v in (("fails", slot.get("a_fail", 0)), ("pending", pend),
                 ("flushed", flushed), ("dropped", store.DROPPED[0]),
                 ("gnss_leak", GNSS_STATE["leaks"]),
                 ("gnss_leak2", GNSS_STATE["leaks2"]),
                 ("mdm_rdy", getattr(modem, "mdm_rdy_n", 0))):
        if v or full:
            ops[k] = v
    # 11.05e O1: why A failed -- in every message of the slot with fails
    # and in the first good one after a series (also across a rotation)
    fw_ = _fail_why(ctx, slot, conn, modem)
    if fw_:
        ops["fail_why"] = fw_
    # 11.05e kap. 3: the frozen build and what the FS shadows (full block)
    if full:
        fz = ctx.get("fz")
        ops["fz"] = fz["n"] if fz else 0
        if fz and fz.get("shadow"):
            ops["shadow"] = list(fz["shadow"])
        if fz and fz.get("utc"):
            ops["fw_build"] = fz["utc"]
    # D11: the step a module restart hit, in the cycle that saw it
    nr = getattr(modem, "mdm_rdy_n", 0)
    if nr != ctx.get("rdy_seen", 0):
        ctx["rdy_seen"] = nr
        ops["mdm_rdy_at"] = modem.mdm_rdy_at
    # D3: the SAS token expiry, in the first telemetry and once a day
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
                ops["leak_" + k] = lk[k]          # D9
    # reset reason, cause and the black box only in the FIRST telemetry
    boot_ops = ctx.pop("boot_ops", None)
    if boot_ops:
        msg["ops"].update(boot_ops)
    label_msg(modem, slot, msg, net)
    if not net.get("rat"):
        net["rat"] = slot["rat"]        # without coverage QNWINFO is silent
    if c:
        msg["conn"] = c
    if prev.get("data"):
        msg["data"] = prev["data"]
    for k in ("health", "dl"):          # D6 / D8 of the previous cycle
        if prev.get(k):
            msg[k] = prev[k]
    if dl and dl.get("sub_ok"):
        msg["dl_req"] = {"id": ctx["seq"], "n": health.DL_N}
    g = gnss_block(net, combo)
    if g:
        msg["gnss"] = g
    # S8: sliding mean of the A windows = the awake reference of revive()
    # (D9: not from a window that looked like a leak)
    if ia is not None and not GNSS_STATE["in_window"] and not leak \
            and not sus:
        r0 = getattr(modem, "i_ref_ma", None)
        modem.i_ref_ma = round(ia if r0 is None else 0.7 * r0 + 0.3 * ia, 2)
        a_ref_add(combo, ia)
    # S7: a pulse was refused by its budget since the last telemetry
    if getattr(modem, "rate_limited", False):
        msg["ops"]["revive_stop"] = "rate_limited"
        modem.rate_limited = False
    # 11.05: the cost of B's "wake -> send" (PWRKEY -> PUBACK of the
    # snapshot) -- a message cannot carry its own cost, like pwr.e_tx_mj
    carry = ctx.pop("b_carry", None)
    if carry:
        pwr.update(carry)
    if GNSS_STATE["in_window"]:
        # a cycle whose window GNSS touched is FLAGGED (excluded from energy)
        msg["gnss_in_window"] = True
        pwr["gnss_mj"] = round(GNSS_STATE["e_mj"], 1)
        GNSS_STATE["in_window"] = False
        GNSS_STATE["e_mj"] = 0.0
    payload = fit_payload(msg)          # the first one carries a black box

    if conn is None:
        _log_bb("A: MQTT unavailable (%s) -> store&forward"
                % ctx.get("fail_why"))
        _a_failed(ctx, slot)
        tx._keep(payload, "A", msg.get("plmn"))
        if not modem.at_ready(tries=2):
            modem.revive("cycle_a")         # C4: deaf, not just no network
        return False, {}

    held = {}

    def hold():
        """D6/D8 right after the PUBACK; its energy and time stay out of
        e_tx / t_tx (they are in health / dl)."""
        e_h, t_h = meter.e_mj, time.ticks_ms()
        held.update(health.after_pub(ctx, combo, HUB, dl))
        held["e"] = meter.e_mj - e_h
        held["t"] = time.ticks_diff(time.ticks_ms(), t_h)
    ok, info = tx.send(payload, "A", conn=conn, flush=False,
                       plmn=msg.get("plmn"), hold=hold if hz else None)
    t_tx_end = time.ticks_ms()
    modem.rrc_rel_at = None             # A6: the first release after this TX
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
           "t_tx_end": t_tx_end}
    if held.get("health"):
        nxt["health"] = held["health"]
    if held.get("dl") is not None:
        nxt["dl"] = held["dl"]
    return True, nxt


# =========================================================================
#  MODE B -- network snapshot of ONE combo
# =========================================================================
def snapshot_b(ctx, slot):
    """Snapshot of the current combo. Returns a result dict.

    Order is a SAFETY requirement: everything a sleeping module cannot do
    comes first; PSM is negotiated LAST. 11.05 (kap. 3): eDRX now runs
    BEFORE PSM (11.01-11.04: after it, with a flush registration), and a
    PSM the network GRANTED (T1) is not switched off: the module is left to
    sleep and watched (UART read-only), PWRKEY wakes it and the snapshot
    leaves as the MO message of a real "wake -> send" cycle; only then
    CPSMS=0 (A cycles stay without PSM). The fields of 11.01-11.04 stay
    (the time series), the new ones are in the blocks sleep and calib."""
    modem, meter, tx = ctx["modem"], ctx["meter"], ctx["tx"]
    log("B: snapshot start (%s/%s)" % (slot["plmn"], slot["rat"]))
    snap = base_msg(slot, "network_snapshot")
    meter.reset()

    # --- 0) the board floor, once per piece and week (kap. 2.3) ----------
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
        # F5: why -- CEREG? (reject cause), QENG, QCSQ while the radio is on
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
    # 11.05e O4: the cell of B's own registration -- inactivity per cell
    # without pairing to a telemetry (TM NB 2.9 -> 3.7 s on one cell)
    cell = dict([(k, net_b[k]) for k in ("cellid", "tac", "earfcn")
                 if net_b.get(k) is not None])
    if cell:
        snap["net"] = cell
    snap["conn"] = {"pdp_ok": pdp_ok}
    if det.get("t_register_s") is not None:
        snap["conn"]["t_register_s"] = det["t_register_s"]

    # --- 2) inactivity timer -- PSM is off, the module cannot sleep ------
    prim = inact_primary()
    snap["timers"] = {"rrc_events": 0, "why": "ok", "trigger": prim}
    t_inact, rrc_ev, why = inact_measure(modem, prim, snap["conn"])
    snap["timers"]["rrc_events"] = rrc_ev
    snap["timers"]["why"] = why
    if t_inact is not None:
        # 11.05d D4: no delta against the VF CZ value (abroad it is noise)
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

    # --- 3) eDRX -- PSM is off since step 1 (11.05: before PSM) ----------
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

    # --- 4) PSM: negotiate; granted -> SLEEP, wake, send (kap. 3) --------
    snap["psm"] = {"req_tau_s": REQ_TAU_S, "req_act_s": MEASURE_ACT_S}
    keep, skip_why = sleep_allowed(modem)
    log("B: negotiating PSM (TAU %s s, Active %s s)%s"
        % (REQ_TAU_S, MEASURE_ACT_S, " -- sleep allowed" if keep else
           " -- no sleep (%s)" % skip_why))
    store.arm("psm:B:%s" % slot["rat"])
    # 11.05a O1 (K6): from keep_if_granted to the verified CPSMS=0 of
    # probe_restore() nothing may leave the module asleep with CPSMS=1 --
    # any exception wakes it, disables PSM and goes on to run_mode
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
    # 11.05a ACT_LOW gate: the module slept, PWRKEY woke it, CPSMS=0 READ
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
        # kap. 2.4: the module says PSM and the current did not drop -- an
        # anomaly with its own message (mode_fail), not only a verdict
        tx.send(fail_msg("B", slot, "urc_only", {"sleep": dict(
            (k, sl[k]) for k in ("e1_t_s", "i_idle_med_ma", "i_plato_ma",
                                 "hw_floor_ma", "drop_ma", "e2_mode",
                                 "sensor") if sl.get(k) is not None)}), "B")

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


def _sleep_bailout(modem):
    """11.05a O1 (K6, pitfall 142): an exception in the B sleep phase. The
    module may sleep with CPSMS=1 and nobody else wakes it (4. 10.: only A
    did, through psm_recover). PWRKEY (psm_wake, revive if it does not
    answer) -> CPSMS=0 verified by reading -> a new registration (CPSMS=0
    applies from the next one, pitfall 4) -> disarm. Every step guarded:
    the original exception goes on from the caller's finally."""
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
    """psm.* of 11.01-11.04 (granted from the +CEREG bits, confirmed by
    AT+QPSMS?; B does not wait for +QPSMTIMER) + the T1 fields."""
    for k in ("granted_tau_s", "granted_act_s", "t_register_s",
              "granted_src", "bits_src", "nw_tau_s", "nw_act_s",
              "timer_tau_s", "timer_act_s", "disable_why",
              "edrx_disable_why", "t_to_psm_s", "psm_by",
              "reg_how", "cereg_raw"):          # 11.05c A1
        if r.get(k) is not None:
            snap["psm"][k] = r[k]
    snap["psm"]["why"] = r.get("why") or psm_why(r)
    for k in ("disable_ok", "edrx_disable_ok", "nw_match", "timer_seen",
              "timer_match", "cfun_ok", "nw_granted", "qpsms_ok",
              "psm_entered", "edrx_pre_skip", "psm_silent",
              "cereg_blind", "tau_legacy"):    # 11.05c A1
        if r.get(k) is not None:
            snap["psm"][k] = bool(r[k])
    if r.get("diag"):
        snap["psm"]["diag"] = r["diag"]  # B7 / F5: why no registration
    if r.get("attempts", 1) > 1:
        snap["psm"]["attempts"] = r["attempts"]


def _b_label_end(modem, slot, snap):
    """The label is NOT overwritten at the end; the end reading is only
    COMPARED (plmn_changed) -- the 3. 9. O2 labels came from that."""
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
    the budget (S7) -- a module nobody can wake sleeps until its TAU (4 h
    on VF NB-IoT). Returns (bool, why)."""
    if not cfg.B_SLEEP_ENABLED:
        return False, "disabled"
    if not (cfg.PWRKEY_ENABLED and cfg.PWRKEY_PIN is not None):
        return False, "no_pwrkey"
    if not modem._pulse_ok("pwrkey"):
        return False, "pulse_budget"
    return True, None


def _sleep_watch(ctx, plan):
    """PASSIVE watch (UART read-only, pitfall 75): the current into 100 ms
    bins + the URCs that time the sleep -- RRC release (+QCSCON: 1,0),
    T3324 start (+QPSMTIMER, pitfall 104), PSM POWER DOWN (E1). tick()
    after every bin (100 ms; S1: <= 500 ms). 11.05a: the bins are allocated
    once for the whole cap (Bins.for_watch: > 400 s -> wider bins, the
    longest B watch 930 s -> 300 ms). plan:
      {"t3324_s": granted Active}  until the entry + PSM_OBSERVE_S
      {"fixed_s": n}               exactly n s (floor, eDRX sleep)
    Returns {"bins", "t_rel_s", "e1_t_s", "timer", "why", "observe_s",
    "urc_log"}. The caller RELEASES the bins (D10: the pool of sleepdet).
    11.05d D15: a release / +QPSMTIMER / PSM POWER DOWN booked AFTER the
    point's CFUN=1 (plan["t_on"]) but before the watch started is taken
    with a NEGATIVE time (30. 10. VF Cat-M: registration seen by CGATT at
    13.2 s, the release at ~5 s -> the watch waited for another one, 90 s,
    "no_release", while the module fell asleep at ~125 s). D16: the first
    URC_LOG_N URCs with their times (urc_log)."""
    modem, meter = ctx["modem"], ctx["meter"]
    out = {"t_rel_s": None, "e1_t_s": None, "timer": None, "why": "ok"}
    fixed = plan.get("fixed_s")
    t3324 = plan.get("t3324_s") or 0
    tol = max(sleepdet.ENTRY_TOL_MIN_S, sleepdet.ENTRY_TOL_FRAC * t3324)
    cap = fixed if fixed else REL_WAIT_S + t3324 + tol + cfg.PSM_OBSERVE_S
    gc.collect()
    b = sleepdet.Bins.for_watch(cap)    # 11.05a: allocated once, at the cap
    if b.fallback:
        out["bins_fallback"] = True     # D10 (W12 bod 2)
    phase = 0
    t0 = time.ticks_ms()
    ulog = []
    if not fixed:
        _pre_watch(modem, plan.get("t_on"), t0, out, ulog)
    while True:
        el_ms = time.ticks_diff(time.ticks_ms(), t0)
        try:
            i = meter.sample() * 1000.0
        except Exception:
            i = 0.0
        if b.add(el_ms, i):
            tick()
            el = el_ms / 1000.0
            for ln in modem.urc_lines():
                s = ln.replace(" ", "")
                _urc_note(ulog, el, s)
                if s.startswith("+QCSCON:") and s.endswith("1,0"):
                    out["t_rel_s"] = el            # T3324 restarts here
                elif s.startswith("+QPSMTIMER:"):
                    out["timer"] = psm_timer_of(ln)
                    if out["t_rel_s"] is None:
                        out["t_rel_s"] = el
                elif "PSMPOWERDOWN" in s and out["e1_t_s"] is None:
                    out["e1_t_s"] = el
            ph = 5 if fixed else 3 if out["e1_t_s"] is not None else \
                2 if out["t_rel_s"] is not None else 1
            if ph != phase:
                phase = ph
                util.crumb("calib" if fixed else "b_sleep", ph)
            if fixed:
                end = fixed
            elif out["e1_t_s"] is not None:
                end = out["e1_t_s"] + cfg.PSM_OBSERVE_S
            elif out["t_rel_s"] is not None:
                end = out["t_rel_s"] + t3324 + tol + cfg.PSM_OBSERVE_S
            elif el >= REL_WAIT_S:
                out["why"] = "no_release"
                break
            else:
                end = None
            if end is not None and el >= min(end, cap):
                break
            if el >= cap:
                out["why"] = "cap"
                break
        time.sleep_ms(1)
    b.close()
    out["bins"] = b
    out["observe_s"] = round(b.t(len(b)), 1)
    if ulog:
        out["urc_log"] = "|".join(ulog)[:URC_LOG_B]
    return out


def _pre_watch(modem, t_on, t0, out, ulog):
    """D15: what the reads booked between the point's CFUN=1 (t_on) and the
    start of the watch (t0) -- times from t0, negative."""
    if t_on is None:
        return

    def before(t):
        if t is None or time.ticks_diff(t, t_on) < 0 \
                or time.ticks_diff(t0, t) < 0:
            return None
        return -round(time.ticks_diff(t0, t) / 1000.0, 1)
    rel = before(modem.rrc_rel_at)
    pt = modem.last_psm_timer
    tpt = before(pt[2]) if pt else None
    if tpt is not None:
        out["timer"] = (pt[0], pt[1])
        ulog.append("%s:PSMT%d/%d" % (tpt, pt[0], pt[1]))
    if rel is None:
        rel = tpt                        # +QPSMTIMER comes AT the release
    else:
        ulog.insert(0, "%s:CSCON0" % rel)
    if rel is not None:
        out["t_rel_s"] = rel
        out["rel_before_watch"] = True
        log("B: the RRC release came %.1f s BEFORE the watch (registration "
            "seen late) -- timed from it (D15)" % -rel)
    e1 = before(modem.psm_down_at)
    if e1 is not None:
        out["e1_t_s"] = e1
        ulog.append("%s:PSMDOWN" % e1)


def _urc_note(ulog, el, s):
    """D16: one URC of the watch into the timeline (spaces removed)."""
    if len(ulog) >= URC_LOG_N:
        return
    t = "%.1f" % el
    if s.startswith("+QCSCON:"):
        ulog.append(t + ":CSCON" + s[-1:])
    elif s.startswith("+QPSMTIMER:"):
        ulog.append(t + ":PSMT" + s[11:].replace(",", "/")[:14])
    elif "PSMPOWERDOWN" in s:
        ulog.append(t + ":PSMDOWN")
    elif s.startswith("+CEREG:"):
        ulog.append(t + ":CEREG" + s[7:8])
    elif s in ("RDY", "APPRDY"):
        ulog.append(t + ":" + s)
    elif s.startswith("+QIURC:"):
        ulog.append(t + ":QIURC")


def _spikes(b, feat, t3324):
    """D16: start times of the first SPIKES_N current spikes after the
    expected PSM entry (t_rel + T3324): bin max over the idle median + the
    event threshold of the run -- paging (regular) or one new connection?"""
    t_rel, idle = feat.get("t_rel_s"), feat.get("i_idle_med_ma")
    thr = feat.get("thr_rel_ma")
    if t_rel is None or idle is None or thr is None or not t3324:
        return None
    lim = idle + thr
    k0 = max(0, int((t_rel + t3324) / b.dt()))
    out, up = [], False
    for k in range(k0, len(b)):
        hi = b.mx(k) > lim
        if hi and not up:
            out.append(round(b.t(k), 1))
            if len(out) >= SPIKES_N:
                break
        up = hi
    return out


def _diag_none(modem):
    """D16: the module did not sleep and answers -- what does it say?"""
    parts = []
    for c in ("AT+QPSMS?", "AT+CPSMS?", "AT+CEREG?", "AT+QCSCON?",
              'AT+QENG="servingcell"'):
        r = modem.at(c, wait=1.0, expect=None) or "-"
        a = " ".join(r.replace("OK", "").split())
        parts.append(a[:DIAG_NONE_ONE_B])
    return "|".join(parts)[:DIAG_NONE_B]


def calib_floor(ctx):
    """The board's floor with the module OFF (kap. 2.3): AT+QPOWD=1, watch
    CALIB_SETTLE_S + CALIB_WATCH_S, PWRKEY 550 ms on (budget S7). Written to
    calib.json only within CALIB_DRIFT_MA of the stored value; a drift
    needs a second measurement (next B). Returns the calib block."""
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
            obs["bins"].release()            # D10: the pool back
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
    """kap. 3 steps 3-5: the open PSM point of B (granted, armed, radio
    on). Watch -> verdict (sleepdet) -> PWRKEY wake -> E5 -> the snapshot
    as the MO message (e_wake_send_mj goes into the next telemetry: a
    message cannot carry its own cost). A module that did NOT sleep and
    answers is closed like 11.04 (CPSMS=0 + CFUN=0) and the snapshot goes
    at the end. Returns True when the snapshot left (or went to pending)."""
    modem, meter, tx = ctx["modem"], ctx["meter"], ctx["tx"]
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
    try:
        feat = sleepdet.analyze(obs["bins"], {"t_rel_s": obs["t_rel_s"],
                                              "t3324_s": t3324,
                                              "e1_t_s": obs["e1_t_s"]},
                                hw_floor_ma=hw,
                                lsb_ma=sleepdet.SENSOR_LSB_MA.get(
                                    cfg.SENSOR_ID, 0.1),
                                v_bus=v, tick=tick)
        if feat.get("verdict") == "none":
            sp = _spikes(obs["bins"], feat, t3324)      # D16
            if sp is not None:
                feat["spikes_s"] = sp
        tr = feat.get("t_rel_s")
        if tr is not None and t3324:
            # D5: the paging period of the idle reference (method K18) --
            # drx_period_s varied 1.6-5 s for a 2.56 s network
            ip = sleepdet.idle_period(obs["bins"],
                                      tr + sleepdet.REF_SETTLE_S,
                                      tr + t3324 - sleepdet.REF_MARGIN_S)
            if ip:
                feat["idle_period_s"] = ip["period_s"]
    except MemoryError:
        # 11.05a O3: no verdict, but the wake and the snapshot go on
        log("B: !! MemoryError in the sleep analysis -- verdict unclear")
        feat = {"verdict": "unclear", "why": "mem",
                "e1_urc": obs["e1_t_s"] is not None,
                "e1_t_s": obs["e1_t_s"], "t_rel_s": obs["t_rel_s"],
                "t3324_s": t3324, "observe_s": obs["observe_s"],
                "hw_floor_ma": hw}
    finally:
        obs["bins"].release()                           # D10: the pool back
    obs["bins"] = None
    gc.collect()
    sl.update(feat)
    for k in ("rel_before_watch", "bins_fallback", "urc_log"):
        if obs.get(k):
            sl[k] = obs[k]              # D15 / D10 / D16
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
    # kap. 2.3, the backup path: no floor yet, PSM proved by E1 + E3
    if not cal and feat.get("e1_urc") and feat.get("e3") \
            and feat.get("i_plato_ma") is not None:
        store.calib_update(cfg.BOARD_ID, cfg.SENSOR_ID, feat["i_plato_ma"],
                           feat.get("plato_sigma_ma"), "psm_plateau",
                           FW_VER, cfg.CALIB_DRIFT_MA, cfg.CALIB_REPEAT_MA)
        sl["calib_from_psm"] = True
    # --- wake -------------------------------------------------------------
    asleep = feat["verdict"] in ("confirmed", "current_only", "urc_only")
    if not asleep and modem.at_ready(tries=2):
        # it never slept: the 11.04 close, the snapshot goes at the end
        sl["wake_by"] = "none"
        if feat.get("verdict") == "none":
            sl["diag_none"] = _diag_none(modem)          # D16
        r2 = modem.psm_point_close(r)
        _psm_fields(snap, r2)
        return False
    e_w0, t_w0 = meter.e_mj, time.ticks_ms()
    modem.reg_lost_at = None
    w = modem.psm_wake()
    reset = False
    if w.get("ok"):
        sl["wake_by"] = "pwrkey"
        sl["t_wake_answer_s"] = w.get("t_wake_answer_s")
        sl["pulse_valid"] = bool(w.get("pulse_valid"))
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
    # --- E5: the same registration? ---------------------------------------
    if modem.wait_registered(30) is not None:
        sl["t_reg_after_wake_s"] = round(
            time.ticks_diff(time.ticks_ms(), t_w0) / 1000.0, 1)
    ip1 = modem.pdp_ip()
    if ip0 and ip1:
        sl["ip_same"] = ip0 == ip1
    lost = modem.reg_lost_at is not None and \
        time.ticks_diff(modem.reg_lost_at, t_w0) >= 0
    # 11.05c A2 (K14, pitfall 150): a PWRKEY wake brings a NEW PDN on
    # BG95 -- a new IP even after a real PSM; ip_same stays a field only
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
    """eDRX sleep (kap. 2.5) behind EDRX_SLEEP_TEST: QSCLK=1 (UART deaf,
    pitfall 94), a passive watch of 3 granted cycles + 30 s, RESET_N out
    (pitfall 122; the new attach is the known price). At most once per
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
            obs["bins"].release()            # D10: the pool back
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


# =========================================================================
#  MODE C -- ranges the network allows
# =========================================================================
def act_requests():
    """Every Active Time [s] the firmware can send (checked at start)."""
    return (MEASURE_ACT_S, PROBE_SWEEP_ACT_S,
            dec_timer(PSM_ACT_EDGE["max"], T3324_UNITS),
            dec_timer(ACT_MIN_REQ, T3324_UNITS),
            dec_timer(ACT_MIN_CONFIRM, T3324_UNITS))


def tau_requests():
    """Every FIXED T3412 [s] the firmware can send. Ladder values derived
    at run time are capped in psm_point() as well."""
    return (REQ_TAU_S, ACT_MIN_TAU_FILL_S,
            dec_timer(PSM_TAU_EDGE["min"], T3412_UNITS),
            dec_timer(TAU_MAX_START, T3412_UNITS),
            dec_timer(TAU_MAX_CONFIRM, T3412_UNITS),
            dec_timer(TAU_MAX_FALLBACK, T3412_UNITS))


def tau_max_safe():
    """The WINDOW TO SLEEP decides, not the TAU length: the Active Time of
    the max ladder must be above the floor."""
    a = dec_timer(PSM_ACT_EDGE["max"], T3324_UNITS)
    return a is not None and a >= MIN_GRANTED_ACT_S


def gates():
    """M0 gates: {"tau320", "act30", "level"[, "why"]}. Both open only
    with MEASURE_LEVEL "full", PWRKEY and revive enabled, a PROVEN pulse
    wake-up (the only fallback when prevention fails, 24. 9.) and a safe
    Active Time. A closed gate degrades, it never stops mode C."""
    level = getattr(cfg, "MEASURE_LEVEL", "stable")
    why = None
    if level != "full":
        why = "level_%s" % level
    elif not cfg.PWRKEY_ENABLED:
        why = "pwrkey_off"
    elif not cfg.REVIVE_ENABLED:
        why = "revive_off"
    elif not store.pwrkey_wake_ok():
        why = "no_wake_proof"
    elif not tau_max_safe():
        why = "act_unsafe"
    g = {"tau320": why is None, "act30": why is None, "level": level}
    if why:
        g["why"] = why
    return g


def gate_act_low(modem=None):
    """ACT_LOW gate (11.05a): (open, why). The Active-30 gate AND
    cfg.ACT_LOW_ENABLED AND a PSM wake by PWRKEY proven by mode B on THIS
    board (health.json psm_wake, CPSMS=0 verified) AND the pulse budget
    (S7). Kept out of gates() -- its keys are part of older tests/data."""
    g = gates()
    if not g["act30"]:
        return False, g.get("why") or "act30"
    if not getattr(cfg, "ACT_LOW_ENABLED", False):
        return False, "disabled"
    if not store.psm_wake_ok(cfg.BOARD_ID):
        return False, "no_psm_wake"
    ok = getattr(modem, "_pulse_ok", None)
    if ok is not None and not ok("pwrkey"):
        return False, "pulse_budget"
    return True, None


def gate_tau320():
    return gates()["tau320"]


def gate_act30():
    return gates()["act30"]


def psm_guard(r, allow_short=False):
    """May the PSM phase go on after this point? Returns (ok, why).
    A missing registration says nothing about the window (pitfall 57).
    allow_short: in the Active-30 round a short Active is the ANSWER."""
    r = r or {}
    if r.get("why") in ("psm_disable_failed", "edrx_disable_failed"):
        return False, r["why"]
    if not r.get("reg_ok") or allow_short:
        return True, None
    ga = r.get("granted_act_s")
    if ga is not None and ga < MIN_GRANTED_ACT_S:
        return False, "act_short"
    return True, None


def probe_msg(slot, plmn, rat, param, edge, req_bits, req_s, granted_s,
              r=None, why=None, skipped=False):
    """One range_probe message = one measuring point. A point without a
    registration (reg_timeout) or a skipped one has NO clamp: that is not
    an answer of the network (M2, pitfall 97)."""
    m = base_msg(slot, "range_probe")
    m["plmn"] = plmn or "unknown"
    m["rat"] = rat
    m["param"] = param
    m["edge"] = edge
    m["req_bits"] = req_bits
    m["req_s"] = req_s
    r = r or {}
    if why or r.get("why"):
        m["why"] = why or r.get("why")
    if skipped:
        m["skipped"] = True            # third state: not measured
        return m
    m["reg_ok"] = bool(r.get("reg_ok"))
    if r.get("reg_ok") and r.get("why") not in ("grant_unconfirmed",
                                                 "psm_silent"):
        # T1b: an unconfirmed grant has NO clamp (not a network answer);
        # 11.05b A1: neither has a quiet floor without a grant
        m["clamp"] = clamp_of(req_s, granted_s)
        if granted_s is not None:
            m["granted_s"] = granted_s  # missing = not granted
    # R9: where and how the point was measured
    for k in ("t_register_s", "earfcn"):
        if r.get(k) is not None:
            m[k] = r[k]
    how = r.get("how") or r.get("reg_how")
    if how:
        m["reg_jak"] = how
    if param.startswith("psm_"):
        # BOTH requests and BOTH granted values at every psm_* point, plus
        # the network's confirmation (AT+QPSMS?, +QPSMTIMER)
        for k in ("req_tau_s", "req_act_s", "granted_tau_s", "granted_act_s",
                  "granted_src", "bits_src", "nw_tau_s", "nw_act_s",
                  "timer_tau_s", "timer_act_s", "t_release_s", "disable_why",
                  "edrx_disable_why", "t_to_psm_s", "psm_by",
                  # 11.05a ACT_LOW
                  "t_rel_s", "act_meas_s", "wake_by", "t_wake_answer_s",
                  "watch_s", "act_low_why",
                  # 11.05c A1: CEREG n=4 blind (legacy T3412)
                  "cereg_raw"):
            if r.get(k) is not None:
                m[k] = r[k]
        for k in ("nw_match", "timer_seen", "timer_match", "disable_ok",
                  "edrx_disable_ok", "cfun_ok", "nw_granted", "qpsms_ok",
                  "psm_entered", "edrx_pre_skip", "psm_silent",
                  "act_capped_by_tau", "cereg_blind", "tau_legacy"):
            if r.get(k) is not None:
                m[k] = bool(r[k])
    else:
        # raw granted code: Quectel and 3GPP tables differ on Cat-M
        for k in ("granted_edrx_bits", "granted_ptw_bits", "edrx_act_type"):
            if r.get(k) is not None:
                m[k] = r[k]
        if r.get("edrx_table_ambiguous"):
            m["edrx_table_ambiguous"] = True
    if r.get("diag"):
        m["diag"] = r["diag"]          # B7: why no registration
    if r.get("lock"):
        m["lock"] = r["lock"]          # S4: locked before the point
    return m


def is_silent(r):
    """11.05b A1 (pitfall 146): a point "asleep" by the current only --
    no PSM POWER DOWN and no network grant (QPSMS? / +QPSMTIMER). 11.05
    reported it as psm_entered with nw_granted True (6. 10. TMCZ Cat-M);
    such a dict is read as silent too."""
    r = r or {}
    if r.get("why") == "psm_silent" or r.get("psm_silent"):
        return True
    return bool(r.get("psm_entered")) and r.get("psm_by") != "urc" \
        and r.get("granted_src") not in GRANT_OK_SRC


def _nap(seconds):
    """A pause of mode C (A4): the radio is off between points, tick()."""
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < int(seconds * 1000):
        tick()
        time.sleep_ms(100)


def _same(a, b, tol=0.01):
    return a is not None and b is not None and abs(a - b) <= tol


def classify_edge(pts, edge):
    """eDRX cycle or PTW at one edge (M4). pts = [(req, granted)] of the
    edge point and the optional confirmation point one code inside.
      edge point exact          -> the table limit, mode "any"
      both -> the same X        -> "clamp", verified
      confirmation exact        -> "default" (the edge got a default),
                                   the confirmation value is the limit
      anything else             -> unverified / "variable"
    Returns {"s", "mode", "bound", "verified"[, "default_s"]}."""
    pts = [p for p in pts if p[0] is not None]
    if not pts:
        return {"mode": "unknown"}
    r0, g0 = pts[0]
    if g0 is None:
        return {"mode": "rejected"}
    if _same(g0, r0):
        return {"s": r0, "mode": "any", "bound": "eq", "verified": True}
    if (g0 < r0) if edge == "min" else (g0 > r0):
        return {"s": g0, "mode": "variable", "verified": False}
    if len(pts) < 2 or pts[1][1] is None:
        return {"s": g0, "mode": "clamp", "bound": "eq", "verified": False}
    r1, g1 = pts[1]
    if _same(g1, g0):
        return {"s": g0, "mode": "clamp", "bound": "eq", "verified": True}
    if _same(g1, r1):
        return {"s": r1, "mode": "default", "bound": "eq", "verified": True,
                "default_s": g0}
    return {"s": g0, "mode": "variable", "verified": False}


def _put(blk, prefix, c):
    """Classification c into a summary block under prefix (no nulls)."""
    blk[prefix + "_mode"] = c["mode"]
    if c.get("s") is not None:
        blk[prefix + "_s"] = c["s"]
    if c.get("bound"):
        blk[prefix + "_bound"] = c["bound"]
    if c.get("verified") is not None:
        blk[prefix + "_verified"] = bool(c["verified"])
    if c.get("default_s") is not None:
        blk[prefix + "_default_s"] = c["default_s"]


def _put_range(blk, prefix, pairs):
    """F7: the grants (and the requests) of a variable edge as numbers;
    the bridge writes "17-25 min pro 2 s-16 min - promenlive"."""
    gs = [g for _r, g in pairs if g is not None]
    rs = [r for r, _g in pairs if r is not None]
    if not gs:
        return
    blk[prefix + "_lo_s"] = min(gs)
    blk[prefix + "_hi_s"] = max(gs)
    if rs:
        blk[prefix + "_req_lo_s"] = min(rs)
        blk[prefix + "_req_hi_s"] = max(rs)


C_INTERRUPTS = ("plmn_drift", "restore_failed", "reg_timeout")


def classify_act_low(g, below=None, g_below=None, req_s=ACT_LOW_REQ_S):
    """ACT_LOW classification (11.05a) -- pure. g = granted Active of the
    2 s request; below = (s, bits) one code below g (prev_act_below), g_below
    = its grant (None = not asked / no answer).
      2 -> 2                  "<= 2 s", verified (0 s is never asked)
      2 -> X, 2 < X < 30      clamp; X - 1 code -> X proves the minimum by
                              granularity (pitfall 101); when that code is
                              the 2 s request itself the first point proves
                              it; another answer -> variable
      2 -> 30                 = 30 s, verified (Active-30 asked 30 already)
      2 -> X > 30 (or < 2)    variable, not verified
    None when g is None (the Active-30 round stays)."""
    if g is None:
        return None
    if g == req_s:
        return {"s": g, "mode": "any", "bound": "le", "verified": True}
    if req_s < g < ACT_FLOOR_S:
        c = {"s": g, "mode": "clamp", "bound": "eq", "verified": False}
        if below is None or below[0] <= req_s:
            c["verified"] = True
        elif g_below == g:
            c["verified"] = True
        elif g_below is not None:
            c["mode"] = "variable"
        return c
    if g == ACT_FLOOR_S:
        return {"s": g, "mode": "clamp", "bound": "eq", "verified": True}
    return {"s": g, "mode": "variable", "verified": False}


def _act_low_watch(ctx, t_on, limit_s, ga):
    """ACT_LOW: wait PASSIVELY for the module to fall asleep. The UART is
    only READ (pitfall 75); every read books PSM POWER DOWN, +QCSCON: 1,0
    and +QPSMTIMER (bg95._rx_seen). Asleep = PSM POWER DOWN after the radio
    went on ("urc"), or without the URC 3 s of quiet current >= PSM_DROP_MA
    below the AWAKE reference of cycle A (S6/S8 "current"; connected -> idle
    is never a drop below it). The limit grows to release + granted +
    ACT_LOW_SLACK_S once the release is seen. One array of 30 floats, no
    list (pitfall 142). Returns (by or None, watch_s)."""
    modem, meter = ctx["modem"], ctx.get("meter")
    n = ACT_LOW_QUIET_N
    ring = array("f", bytes(4 * n))
    k = 0
    ref = getattr(modem, "i_ref_ma", None)
    t0 = time.ticks_ms()
    by = None
    while True:
        modem.urc_lines()
        d = modem.psm_down_at
        if d is not None and (t_on is None or time.ticks_diff(d, t_on) >= 0):
            by = "urc"
            break
        if meter is not None and ref is not None:
            try:
                ring[k % n] = meter.sample() * 1000.0
                k += 1
            except Exception:
                pass
            if k >= n:
                m = sum(ring) / n
                if max(ring) < m + 15 and ref - m >= PSM_DROP_MA:
                    by = "current"
                    break
        el = time.ticks_diff(time.ticks_ms(), t0) / 1000.0
        lim = limit_s
        rel = modem.rrc_rel_at
        if rel is not None and time.ticks_diff(rel, t0) >= 0:
            lim = max(lim, time.ticks_diff(rel, t0) / 1000.0 + ga
                      + ACT_LOW_SLACK_S)
        if el >= lim:
            break
        tick()
        time.sleep_ms(100)
    return by, round(time.ticks_diff(time.ticks_ms(), t0) / 1000.0, 1)


def act_low_failed(r):
    """Why an ACT_LOW point failed (None = fine): the wake needed revive or
    did not happen, CPSMS=0 was not verified (pitfall 143). 11.05c A1b: an
    act_low_blind point (the registration not seen while CEREG n=4 was
    blind) closed by a revive that WORKED is not a failure -- no skip."""
    if r.get("why") == "act_low_blind" and r.get("wake_by") != "failed" \
            and r.get("disable_why") != "revived_fail":
        return None
    if r.get("why") == "psm_disable_failed":
        return "psm_disable_failed"
    if r.get("wake_by") in ("revive", "failed"):
        return "wake_" + r["wake_by"]
    if r.get("disable_why") in ("revived_ok", "revived_fail"):
        return r["disable_why"]
    return None


def act_low_point(ctx, tau_b, act_b, inact_s):
    """ONE ACT_LOW point (11.05a). keep_if_granted="act_low": a grant
    (QPSMS? or, T1b, a lost QPSMS? read) leaves the point OPEN -- PSM armed,
    radio on, the module may sleep. Then the passive watch (limit =
    inactivity + granted Active + 30 s), PWRKEY (revive when it does not
    answer), CPSMS=0 FIRST and verified by reading (granted Active 2 s:
    nothing in between), eDRX off, radio off (psm_point_close), and only
    then init() (a PSM wake restarts the AT layer, pitfall 121).
    Measured: t_rel_s (radio on -> +QCSCON: 1,0), t_to_psm_s (radio on ->
    PSM POWER DOWN), act_meas_s = PSM - release (the granted Active by
    time), wake_by, t_wake_answer_s, watch_s. A grant >= ACT_LOW_WATCH_MAX_S
    is closed at once (a safe window, no sleep). Not slept within the
    limit: closed like Active-30, why "no_psm" (the grant stands)."""
    modem = ctx["modem"]
    r = modem.probe_psm(tau_b, act_b, PSM_REG_TIMEOUT_S, diag_pre=False,
                        keep_if_granted="act_low")
    if not r.get("open"):
        if r.get("cereg_blind") and r.get("how") not in ("urc", "cereg",
                                                         "cgatt"):
            # 11.05c A1b: CEREG n=4 blind and the attach not seen in time
            # (14. 10. 23003/catm) -- closed safely as before, a reason of
            # its own, not a failure of the combo
            r["why"] = "act_low_blind"
        return r
    t_on = r.get("t_on")
    ga = r.get("granted_act_s")
    if ga is not None and ga >= ACT_LOW_WATCH_MAX_S:
        log("C: ACT_LOW granted Active %s s -- a safe window, closed at once"
            % ga)
        r = modem.psm_point_close(r)
        r["act_low_why"] = "act_long"
        return r
    lim = (inact_s or ACT_LOW_INACT_S) + (ga or 0) + ACT_LOW_SLACK_S
    log("C: ACT_LOW %s granted (%s, Active %s s) -- the module may sleep; "
        "watching up to %d s, UART read-only"
        % (act_b, r.get("granted_src"), ga, lim))
    by, r["watch_s"] = _act_low_watch(ctx, t_on, lim, ga or 0)
    # T1b: +QPSMTIMER during the watch confirms a grant QPSMS? did not
    lt = modem.last_psm_timer
    if lt and not r.get("timer_seen") and (
            t_on is None or time.ticks_diff(lt[2], t_on) >= 0):
        r.update({"timer_seen": True, "timer_tau_s": lt[0],
                  "timer_act_s": lt[1]})
    rel, down = modem.rrc_rel_at, modem.psm_down_at
    if rel is not None and t_on is not None \
            and time.ticks_diff(rel, t_on) >= 0:
        r["t_rel_s"] = round(time.ticks_diff(rel, t_on) / 1000.0, 1)
    if by:
        t_w = time.ticks_ms()
        w = {}
        try:
            w = modem.psm_wake(init=False)
        except Exception as e:
            log("C: !! ACT_LOW psm_wake: %r" % (e,))
        if w.get("ok"):
            r["wake_by"] = "pwrkey"
            r["t_wake_answer_s"] = w.get("t_wake_answer_s")
        else:
            rv = modem.revive("act_low")
            r["wake_by"] = "revive" if rv.get("ok") else "failed"
            if rv.get("ok"):
                r["t_wake_answer_s"] = round(
                    time.ticks_diff(time.ticks_ms(), t_w) / 1000.0, 1)
        modem._psm_entered(r, by, t_on)
        if by == "urc" and rel is not None and down is not None \
                and time.ticks_diff(down, rel) >= 0:
            r["act_meas_s"] = round(time.ticks_diff(down, rel) / 1000.0, 1)
    r = modem.psm_point_close(r)          # CPSMS=0 verified, radio off
    if r.get("disable_why") == "revived_ok" and not r.get("wake_by"):
        r["wake_by"] = "revive"            # it slept, the close found it
    if r.get("wake_by") in ("pwrkey", "revive"):
        modem.init(pulse=False)            # radio off: no PSM any more
        if getattr(modem, "_ca", None):
            modem.tls_setup(modem._ca)
    if not by and not r.get("psm_entered") and r.get("why") == "ok":
        r["why"] = "no_psm"
    log("C: ACT_LOW %s -> Active %s s, %s (wake %s, measured %s s, watch "
        "%s s)" % (act_b, r.get("granted_act_s"), r.get("why"),
                   r.get("wake_by"), r.get("act_meas_s"), r.get("watch_s")))
    return r


def ranges_c(ctx, slot):
    """Mode C on the current combo: what the network allows. IT NEVER
    SLEEPS. Returns {"ok", "summary", "plmn", "points", "plmn_changed"}.

    Order: warm-up, TAU min ladder, TAU max ladder (Active max rides on
    it), Active 30 s (last PSM round, behind the gate), eDRX E1-E4. Every
    point is kept in RAM and SENT only after probe_restore(), together with
    one range_summary -- the single source for the dashboard table (M5).
    The series ends early on psm_disable_failed, act_short (PSM only) or
    plmn_drift; phases not run go out as skipped points.

    S4 (11.04): every point runs on the SLOT's network, locked (29. 9.:
    after a watchdog reset "TMCZ Cat-M" ran with COPS=0 and measured
    Vodafone). T1: a PSM point the network did not confirm is not_granted.
    S6: a point where the module slept is psm_entered, the series goes on."""
    modem = ctx["modem"]
    tgt = slot.get("plmn")
    if tgt and tgt in cfg.PLMN_RAT:
        modem.lock_target = (tgt, slot["rat"])
    try:
        return _ranges_c(ctx, slot)
    finally:
        modem.lock_target = None


def _ranges_c(ctx, slot):
    modem, tx = ctx["modem"], ctx["tx"]
    meter = ctx.get("meter")
    rat = slot["rat"]
    plmn0 = None
    if getattr(modem, "lock_target", None):
        # locked on the slot's network -> that IS the series network; a
        # drift makes every point plmn_drift (never counted to the slot)
        if modem.ensure_lock() != "drift":
            plmn0 = modem.lock_target[0]
    plmn0 = plmn0 or modem.registered_plmn() or slot["plmn"]
    t0 = time.ticks_ms()
    e0 = getattr(meter, "e_mj", None)
    gt = gates()
    msgs = []
    st = {"stop": False, "why": None, "n": 0, "budget": 0, "flush": False,
          "tau": [], "answered": 0, "reg_to": 0,
          # 11.05b: A4 pause due, A3 exact grants, A2 Active capped by TAU
          "burst": False, "exact": [], "capped": False,
          "legacy": False,                 # 11.05c A1: a legacy T3412
          # F7: (request, grant) per TAU ladder -- a variable edge is
          # written as the range it really had, not "X ?"
          "lad": {"min": [], "max": []}}
    # how many answered PSM points the network confirmed (M5 + 25. 9.)
    conf = {"points": 0, "nw_match": 0, "timer_expected": 0,
            "timer_seen": 0, "timer_match": 0, "nw_granted": 0,
            "not_granted": 0, "unconfirmed": 0, "psm_entered": 0,
            "silent": 0}
    psm, edrx = {}, {}
    if gt["level"] == "full" and not gt["tau320"]:
        # "full" was wanted, the evidence is missing: say so (M0)
        log("C: !! gates closed (%s) -- 12.9 d max, no Active 30 s"
            % gt.get("why"))
        msgs.append(fail_msg("C", slot, "edges_unsafe", {"gates": gt}))

    def stop(why):
        if not st["stop"]:
            log("C: !! PSM phase ends (%s)" % why)
        st["stop"], st["why"] = True, why

    def drift_of(r):
        """Was the point measured on the network the label claims?"""
        p = (r or {}).get("plmn")
        if not p or not plmn0 or p == plmn0:
            return None
        log("C: !! FINDING: point ran on %s, series is %s" % (p, plmn0))
        return p

    def count_psm(r):
        """Keep every granted TAU (range check) and count the network's
        confirmations of an answered PSM point. T1: a point the network
        did not confirm is counted apart and never enters a range.
        11.05b A1: a quiet floor without a grant (psm_silent) is counted
        apart too and switches nothing to "granted"; only qpsms / urc
        values enter the ranges and the A3 list of exact grants."""
        if r.get("tau_legacy"):
            st["legacy"] = True            # 11.05c A1: decihours seen
        if is_silent(r):
            conf["silent"] += 1
            return
        if r.get("psm_entered"):
            conf["psm_entered"] += 1
        if r.get("why") == "not_granted":
            conf["not_granted"] += 1
            return
        if r.get("why") == "grant_unconfirmed":
            conf["unconfirmed"] += 1       # T1b: no answer, no range
            return
        if not r.get("reg_ok") or r.get("granted_tau_s") is None:
            return
        conf["nw_granted"] += 1 if r.get("nw_granted") else 0
        if r.get("granted_src") in GRANT_OK_SRC:
            st["tau"].append(r["granted_tau_s"])
            if r.get("req_tau_s") == r["granted_tau_s"]:
                st["exact"].append(r["granted_tau_s"])     # A3
        conf["points"] += 1
        conf["nw_match"] += 1 if r.get("nw_match") else 0
        ga = r.get("granted_act_s")
        if ga is not None and ga >= PSM_TIMER_MIN_ACT_S:
            conf["timer_expected"] += 1
        conf["timer_seen"] += 1 if r.get("timer_seen") else 0
        conf["timer_match"] += 1 if r.get("timer_match") else 0

    def skip(param, edge, bits, s, why=None):
        msgs.append(probe_msg(slot, plmn0, rat, param, edge, bits, s, None,
                              why=why or st["why"], skipped=True))

    def point(kind, param, edge, a_bits, b_bits, timeout_s, allow_short):
        """One point + one retry on reg_timeout (the timed-out attempt is
        sent too). Returns r, or None when not run / measured elsewhere."""
        if st["stop"] or st["budget"] <= 0:
            return None
        st["budget"] -= 1
        r = None
        for _attempt in range(1 + PSM_RETRIES):
            if _attempt or st["burst"]:
                # 11.05b A4: never at once -- a cell search is not over
                # in seconds; after every 3rd reg_timeout a longer pause
                pz = REG_BURST_PAUSE_S if st["burst"] else REG_RETRY_PAUSE_S
                st["burst"] = False
                log("C:   pause %d s before the %s (reg_timeout %d in the "
                    "run)" % (pz, "retry" if _attempt else "next point",
                              st["reg_to"]))
                _nap(pz)
            if kind == "psm":
                store.arm("psm:%s:%s/%s" % (rat, a_bits, b_bits))
                r = modem.probe_psm(a_bits, b_bits, timeout_s,
                                    timer_wait_s=PSM_TIMER_WAIT_S,
                                    diag_pre=not allow_short)
            else:
                store.arm("edrx:%s:%s/%s" % (rat, a_bits, b_bits))
                r = modem.probe_edrx(a_bits, b_bits, rat, timeout_s,
                                     flush_psm=st["flush"])
                st["flush"] = False
            store.disarm()
            st["n"] += 1
            if kind == "psm" and r.get("reg_ok") and r.get("why") == "ok":
                if r.get("nw_granted") is False and r.get("qpsms_ok") \
                        and not r.get("timer_seen"):
                    # T1: QPSMS? answered without network values and no
                    # +QPSMTIMER -- +CEREG only echoed the request (123)
                    r = dict(r)
                    r["why"] = "not_granted"
                elif r.get("granted_src") == "unconfirmed":
                    # T1b: QPSMS? did not answer -- neither granted nor
                    # refused; unknown like reg_timeout (author 29. 9.)
                    r = dict(r)
                    r["why"] = "grant_unconfirmed"
            dr = drift_of(r)
            why = "plmn_drift" if dr else None
            k0 = len(msgs)
            if kind == "psm":
                req_t = dec_timer(a_bits, T3412_UNITS)
                req_a = dec_timer(b_bits, T3324_UNITS)
                if is_silent(r) and r.get("why") != "psm_silent":
                    # A1: an 11.05-shaped dict (psm_entered by the current,
                    # nw_granted True) is a quiet floor, not a grant
                    r = dict(r)
                    r.update({"why": "psm_silent", "psm_silent": True,
                              "psm_entered": False, "nw_granted": False})
                ga_, gt_ = r.get("granted_act_s"), r.get("granted_tau_s")
                if ga_ is not None and gt_ is not None and req_a \
                        and ga_ <= gt_ and ga_ < req_a \
                        and r.get("granted_src") in GRANT_OK_SRC:
                    # 11.05b A2 (pitfall 145): the network keeps T3324 <=
                    # T3412 -- an Active cut by the TAU is not its maximum
                    r = dict(r)
                    r["act_capped_by_tau"] = True
                    st["capped"] = True
                ng = r.get("why") in ("not_granted", "grant_unconfirmed",
                                      "psm_silent") or is_silent(r)
                if param == "psm_tau":
                    m = probe_msg(slot, plmn0, rat, param, edge, a_bits,
                                  req_t, None if ng else
                                  r.get("granted_tau_s"), r, why)
                else:
                    m = probe_msg(slot, plmn0, rat, param, edge, b_bits,
                                  req_a, None if ng else
                                  r.get("granted_act_s"), r, why)
                msgs.append(m)
                log("C:   %s %s/%s -> TAU %s, Active %s (%s)"
                    % (param, a_bits, b_bits, r.get("granted_tau_s"),
                       r.get("granted_act_s"), r.get("why")))
            else:
                e_s, p_s = edrx_seconds(a_bits, rat), ptw_seconds(b_bits, rat)
                msgs.append(probe_msg(slot, plmn0, rat, "edrx_cycle", edge,
                                      a_bits, e_s, r.get("granted_edrx_s"),
                                      r, why))
                msgs.append(probe_msg(slot, plmn0, rat, "edrx_ptw", edge,
                                      b_bits, p_s, r.get("granted_ptw_s"),
                                      r, why))
                log("C:   eDRX %s/%s -> %s s, PTW %s s (%s)"
                    % (a_bits, b_bits, r.get("granted_edrx_s"),
                       r.get("granted_ptw_s"), r.get("why")))
            if dr:
                # kept (it cost a registration) but out of classification
                for m in msgs[k0:]:
                    m["inconclusive"] = True
                    m["plmn_at_point"] = dr
                stop("plmn_drift")
                return None
            if r.get("why") == "reg_timeout":
                st["reg_to"] += 1          # F4: a C without any answer
                if st["reg_to"] % REG_BURST_N == 0:
                    st["burst"] = True     # A4: a longer pause next
            else:
                break
        if r.get("reg_ok"):
            st["answered"] += 1
        if kind == "psm":
            count_psm(r)
            ok, why = psm_guard(r, allow_short)
            if not ok:
                stop(why)
        elif r.get("why") == "psm_disable_failed":
            stop("psm_disable_failed")
        return r

    def psm_point(param, edge, tau_b, act_b, timeout_s=PSM_REG_TIMEOUT_S,
                  allow_short=False):
        """PSM point with the HARD CAPS enforced at the call (M0)."""
        tau_s = dec_timer(tau_b, T3412_UNITS) or 0
        act_s = dec_timer(act_b, T3324_UNITS) or 0
        if tau_s > TAU_MAX_CEIL_S or act_s < ACT_FLOOR_S:
            log("C: !! %s/%s is outside the hard caps -- not sent"
                % (tau_b, act_b))
            return None
        return point("psm", param, edge, tau_b, act_b, timeout_s,
                     allow_short)

    def answer(r, key):
        """(answered, granted): answered False = no network answer;
        not_granted (T1) = answered, nothing granted."""
        if not r or not r.get("reg_ok"):
            return False, None
        if r.get("why") in ("grant_unconfirmed", "act_low_blind") \
                or is_silent(r):
            return False, None             # T1b / A1: no answer of the network
        if r.get("why") == "not_granted":
            return True, None
        g = r.get(key)
        if g is not None and key in ("granted_tau_s", "granted_act_s")                 and r.get("granted_src") not in GRANT_OK_SRC:
            return False, None             # A1: a PSM value nobody confirmed
        return True, g

    # --- PSM phase --------------------------------------------------------
    short = bool(ctx.get("c_short"))
    if rat in PROBE_PSM_RATS and short:
        # D18: one confirmation point instead of the warm-up and the
        # ladders; the rest of the phase sees "stopped" and asks nothing
        log("C: short series (D18) -- the last profile: no PSM, no eDRX")
        st["budget"] = 1
        r_s = psm_point("psm_tau", "min", enc_timer(REQ_TAU_S, T3412_UNITS),
                        enc_timer(PROBE_SWEEP_ACT_S, T3324_UNITS))
        if r_s and r_s.get("granted_src") in GRANT_OK_SRC \
                and r_s.get("why") == "ok":
            st["short_changed"] = True
            log("C: !! PSM granted now -- the next P runs the full series")
        stop("c_short")
    if rat in PROBE_PSM_RATS:
        if PROBE_WARMUP and not short:
            # the first cfun_cycle of a series was unreliable 4 times
            log("C: warm-up point (discarded)")
            store.arm("psm:%s:warmup" % rat)
            w = modem.probe_psm(enc_timer(REQ_TAU_S, T3412_UNITS),
                                enc_timer(PROBE_SWEEP_ACT_S, T3324_UNITS),
                                PSM_REG_TIMEOUT_S)
            store.disarm()
            st["n"] += 1
            ok_w, why_w = psm_guard(w)
            if not ok_w:
                stop(why_w)

        # TAU minimum (universal, author 25. 9.): 2 s -> L, then the value
        # just below L decides WHAT L is:
        #   -> L again      L is the minimum (clamp), proven by granularity
        #   -> lower value  L is a DEFAULT: bisection finds the lowest
        #                   request that does NOT get L; the minimum is what
        #                   THAT request is granted (a clamp zone 3 h -> 4 h
        #                   gives 4 h, not 3 h) and requests below it get
        #                   the default (tau_default_below_s)
        #   -> higher value no zone model fits -> variable
        # Model (pitfall 107): out-of-range requests below the minimum get
        # the default, in range the grant never falls as the request rises.
        st["budget"] = BUDGET_TAU_MIN
        act_b = enc_timer(PROBE_SWEEP_ACT_S, T3324_UNITS)

        def ask_min(tau_b):
            ok, g = answer(psm_point("psm_tau", "min", tau_b, act_b),
                           "granted_tau_s")
            if ok and g is not None:
                st["lad"]["min"].append((dec_timer(tau_b, T3412_UNITS), g))
            return ok, g

        def min_search(dflt, top, g_top):
            """The default zone ends in (2 s, top]: find the lowest encodable
            request whose grant is NOT the default dflt."""
            enc = tau_encodable(top[0])
            vals = [v for v, _b in enc]
            bits = dict(enc)
            grant = {len(vals) - 1: g_top}
            lo, hi, fits = 0, len(vals) - 1, True
            while hi - lo > 1:
                mid = (lo + hi) // 2
                ok_m, g_m = ask_min(bits[vals[mid]])
                if not ok_m or g_m is None:
                    break
                if g_m == dflt:
                    lo = mid
                else:
                    fits = fits and g_m <= grant[hi]
                    grant[mid], hi = g_m, mid
            g = grant[hi]
            done = hi - lo == 1 and fits
            return {"s": g, "bound": "eq" if done else "le", "verified": done,
                    "mode": ("variable" if not fits
                             else "default" if g == vals[hi] else "clamp"),
                    "default_s": dflt, "default_below_s": vals[hi]}

        tau_b = PSM_TAU_EDGE["min"]
        req = dec_timer(tau_b, T3412_UNITS)
        was = st["stop"]
        if was:
            skip("psm_tau", "min", tau_b, req)
        ok, x = ask_min(tau_b)
        c = {"mode": "skipped" if was else "unknown"}
        if ok and x is None:
            c = {"mode": "rejected"}
        elif ok and x <= req:
            c = {"s": x, "mode": "any" if x == req else "variable",
                 "bound": "eq", "verified": x == req}
        elif ok:
            c = {"s": x, "mode": "clamp", "bound": "eq", "verified": False}
            below = prev_tau_below(x)
            ok_d, g_d = ask_min(below[1]) if below else (False, None)
            if ok_d and g_d == x:
                c["verified"] = True
            elif ok_d and g_d is not None and g_d < x:
                c = min_search(x, below, g_d)
            elif ok_d:
                c["mode"] = "variable"
        _put(psm, "tau_min", c)
        if c.get("default_s") is not None:
            psm["tau_default_s"] = c["default_s"]
            psm["tau_default_below_s"] = c["default_below_s"]
            del psm["tau_min_default_s"]
        log("C: TAU min: %s" % (c,))

        # TAU maximum (M1): 27 d -> 40 d, or X -> X exactly + next above X.
        # An answer BELOW a granted value is a default above the range, not
        # the maximum (author 25. 9.) -- the search then walks up to it.
        # Active max (11 160 s) is requested at every point of this ladder.
        st["budget"] = BUDGET_TAU_MAX
        act_b = PSM_ACT_EDGE["max"]
        ceil_s = TAU_MAX_CEIL_S if gt["tau320"] else TAU_FALLBACK_CEIL_S
        start = TAU_MAX_START if gt["tau320"] else TAU_MAX_FALLBACK
        req = dec_timer(start, T3412_UNITS)
        acts = []

        a_req = dec_timer(act_b, T3324_UNITS)

        def ask_max(tau_b):
            r = psm_point("psm_tau", "max", tau_b, act_b)
            ok, g = answer(r, "granted_tau_s")
            if ok and g is not None and r.get("granted_act_s") is not None \
                    and g > a_req:
                # 11.05b A2: an Active from a TAU below the request is the
                # TAU's cap (T3324 <= T3412), never the Active maximum;
                # a not_granted echo never gives one (A1)
                acts.append(r["granted_act_s"])
            if ok and g is not None:
                st["lad"]["max"].append((dec_timer(tau_b, T3412_UNITS), g))
            return ok, g

        def max_search(dflt, first, g_first):
            """The default zone starts in (first, req]: find the highest
            encodable request whose grant is NOT the default dflt."""
            enc = [(v, b) for v, b in tau_encodable(ceil_s)
                   if first[0] <= v <= req]
            vals = [v for v, _b in enc]
            bits = dict(enc)
            grant = {0: g_first}
            lo, hi, fits = 0, len(vals) - 1, True
            while hi - lo > 1:
                mid = (lo + hi) // 2
                ok_m, g_m = ask_max(bits[vals[mid]])
                if not ok_m or g_m is None:
                    break
                if g_m == dflt:
                    hi = mid
                else:
                    fits = fits and g_m >= grant[lo]
                    grant[mid], lo = g_m, mid
            done = hi - lo == 1 and fits
            return {"s": grant[lo], "bound": "eq" if done else "ge",
                    "verified": done, "default_s": dflt,
                    "mode": "default" if fits else "variable"}

        was = st["stop"]
        if was:
            skip("psm_tau", "max", start, req)
        ok, x = ask_max(start)
        c = {"mode": "skipped" if was else "unknown"}
        if ok and x is None:
            c = {"mode": "rejected"}
        elif ok and x == req:
            c = {"s": req, "mode": "any", "bound": "ge", "verified": True}
            if start == TAU_MAX_START:
                top = dec_timer(TAU_MAX_CONFIRM, T3412_UNITS)
                ok_b, g_b = ask_max(TAU_MAX_CONFIRM)
                if ok_b and g_b == top:
                    c["s"] = top                     # max >= 40 d
                elif ok_b and g_b == req:
                    c = {"s": req, "mode": "clamp", "bound": "eq",
                         "verified": True}           # 27 d confirmed
                elif ok_b and g_b is not None and g_b < req:
                    # 40 d got a DEFAULT; nothing is encodable between
                    # 27 d and 40 d, so 27 d is the maximum
                    c = {"s": req, "mode": "default", "bound": "eq",
                         "verified": True, "default_s": g_b}
                elif ok_b and g_b is not None:
                    c = {"s": g_b, "mode": "variable", "verified": False}
                else:
                    c["verified"] = False
        elif ok and x > req:
            c = {"s": x, "mode": "variable", "verified": False}
        elif ok:
            # X < request: a clamp down or a default. X exactly, then the
            # next encodable value above X: -> X proves the maximum; a
            # larger grant proves X was a default.
            c = {"s": x, "mode": "clamp", "bound": "eq", "verified": False}
            bx = enc_exact(x)
            ok_c, g_c = ask_max(bx) if bx else (False, None)
            nxt = next_tau_above(x, ceil_s)
            ok_d, g_d = ask_max(nxt[1]) if nxt else (False, None)
            if ok_c and g_c != x:
                c["mode"] = "variable"
            elif ok_c and ok_d and g_d == x:
                c["verified"] = True
            elif ok_d and g_d is not None and g_d > x:
                c = max_search(x, nxt, g_d)
            elif ok_d and g_d is not None:
                c["mode"] = "variable"
        if c.get("mode") == "clamp" \
                and c.get("s") == psm.get("tau_default_s"):
            # the maximum IS the network default (TMCZ / NB-IoT 12.9 d)
            c["mode"] = "default"
        _put(psm, "tau_max", c)
        log("C: TAU max: %s" % (c,))
        if acts:
            psm["act_max_s"] = acts[0]
            psm["act_max_bound"] = "eq"
            psm["act_max_mode"] = "any" if acts[0] == a_req else "clamp"
            if len(acts) > 1 and min(acts) != max(acts):
                psm["act_max_mode"] = "variable"

        # Active 30 s (M3): the LAST PSM round, behind the gate. A short
        # Active is the answer here, not a reason to stop.
        if gt["act30"] and not getattr(cfg, "ACT30_ENABLED", True):
            log("C: Active 30 s round skipped (ACT30_ENABLED = False)")
        if gt["act30"] and getattr(cfg, "ACT30_ENABLED", True):
            st["budget"] = BUDGET_ACT
            tau_b = enc_timer(ACT_MIN_TAU_FILL_S, T3412_UNITS)
            req = dec_timer(ACT_MIN_REQ, T3324_UNITS)
            was = st["stop"]
            if was:
                skip("psm_act", "min", ACT_MIN_REQ, req)
            ok, x = answer(psm_point("psm_act", "min", tau_b, ACT_MIN_REQ,
                                     PSM_REG_TIMEOUT_ACT30_S, True),
                           "granted_act_s")
            c = {"mode": "skipped" if was else "unknown"}
            if ok and x is None:
                c = {"mode": "rejected"}
            elif ok and x <= req:
                # below 30 s is never asked: "<= x"
                c = {"s": x, "mode": "any", "bound": "le", "verified": True}
            elif ok:
                c = {"s": x, "mode": "clamp", "bound": "eq", "verified": False}
                if x > dec_timer(ACT_MIN_CONFIRM, T3324_UNITS):
                    ok_b, g_b = answer(psm_point(
                        "psm_act", "min", tau_b, ACT_MIN_CONFIRM,
                        PSM_REG_TIMEOUT_ACT30_S, True), "granted_act_s")
                    if ok_b and g_b == x:
                        c["verified"] = True
                    elif ok_b:
                        c["mode"] = "variable"
            _put(psm, "act_min", c)
            log("C: Active min: %s" % (c,))

        # One range check over every TAU grant of the run: a grant that is
        # not a known default must lie inside [min, max], else the zone
        # model failed and that edge is not verified.
        dflt = (psm.get("tau_default_s"), psm.get("tau_max_default_s"))
        seen = [g for g in st["tau"] if g not in dflt]
        if seen and psm.get("tau_min_s") is not None \
                and min(seen) < psm["tau_min_s"]:
            psm.update({"tau_min_s": min(seen), "tau_min_mode": "variable",
                        "tau_min_bound": "le", "tau_min_verified": False})
        if seen and psm.get("tau_max_s") is not None \
                and psm.get("tau_max_bound") == "eq" \
                and max(seen) > psm["tau_max_s"]:
            psm.update({"tau_max_s": max(seen), "tau_max_mode": "variable",
                        "tau_max_bound": "ge", "tau_max_verified": False})
        # F7: a variable edge as the range it had (2. 10.: "17 min ?" for
        # 2 s -> 1020 s and 960 s -> 1500 s on VF CZ / Cat-M)
        for edge in ("min", "max"):
            if psm.get("tau_%s_mode" % edge) == "variable":
                _put_range(psm, "tau_" + edge, st["lad"][edge] or
                           [(None, g) for g in seen])
        # 11.05b A3: the lower bound of the maximum = the largest EXACT
        # grant of the whole run (6. 10. TMCZ NB: the ladder of the maximum
        # stopped at 5.8 d, the sweep of the minimum got 12.5 d exactly)
        ex = max(st["exact"]) if st["exact"] else None
        if ex is not None and not (psm.get("tau_max_bound") == "eq"
                                   and psm.get("tau_max_verified")) \
                and (psm.get("tau_max_s") is None or ex > psm["tau_max_s"]):
            log("C: TAU max >= %d s from the run (exact grant), ladder said "
                "%s" % (ex, psm.get("tau_max_s")))
            psm.update({"tau_max_s": ex, "tau_max_bound": "ge",
                        "tau_max_verified": False, "tau_max_src": "run"})
            if psm.get("tau_max_mode") in (None, "rejected", "unknown",
                                           "skipped"):
                psm["tau_max_mode"] = "unknown"
        if st["capped"]:
            psm["act_cap_rule"] = "le_tau"    # A2: a finding about the network
        if st["legacy"]:
            psm["tau_legacy"] = True          # 11.05c A1: legacy T3412 seen
        # T1: the network confirmed no point at all -> it gives no PSM
        if conf["not_granted"] and not conf["nw_granted"] \
                and not conf["psm_entered"]:
            psm["why"] = "not_granted"
            psm["nw_granted"] = False
            log("C: PSM not granted by the network (+CEREG only echoes the "
                "request, pitfall 123)")
        elif conf["nw_granted"] or conf["psm_entered"]:
            psm["nw_granted"] = True

    # --- eDRX phase (M4) --------------------------------------------------
    if rat in PROBE_EDRX_RATS and rat in EDRX_EDGE:
        if st["stop"] and (PSM_ACT_SHORT_STOPS_EDRX
                           or st["why"] not in ("act_short", "c_short")):
            for edge in ("min", "max"):
                skip("edrx_cycle", edge, EDRX_EDGE[rat][edge],
                     edrx_seconds(EDRX_EDGE[rat][edge], rat))
                skip("edrx_ptw", edge, PTW_EDGE[edge],
                     ptw_seconds(PTW_EDGE[edge], rat))
            edrx["why"] = "skipped"
        else:
            st["stop"], st["budget"] = False, BUDGET_EDRX
            # the first point after PSM needs a registration without PSM
            st["flush"] = rat in PROBE_PSM_RATS
            res = {}
            if short:
                st["budget"] = 1                  # D18: the min edge only
            for edge in ("min", "max"):
                e_b, p_b = EDRX_EDGE[rat][edge], PTW_EDGE[edge]
                e_s, p_s = edrx_seconds(e_b, rat), ptw_seconds(p_b, rat)
                if short and edge == "max":
                    skip("edrx_cycle", edge, e_b, e_s, "c_short")
                    skip("edrx_ptw", edge, p_b, p_s, "c_short")
                    continue
                if res.get("why") == "not_used" or st["stop"]:
                    nu = "not_used" if res.get("why") == "not_used" else None
                    skip("edrx_cycle", edge, e_b, e_s, nu)
                    skip("edrx_ptw", edge, p_b, p_s, nu)
                    continue
                r = point("edrx", "edrx", edge, e_b, p_b,
                          PROBE_REG_TIMEOUT_S, False) or {}
                if r.get("why") == "not_used":
                    res["why"] = "not_used"     # the cell does not use eDRX
                    continue
                ok, ge = answer(r, "granted_edrx_s")
                gp = r.get("granted_ptw_s") if ok else None
                cyc, ptw = [(e_s, ge)], [(p_s, gp)]
                if ok and r.get("why") == "ok":
                    res["why"] = "ok"
                # confirmation one code inside when the edge was moved
                moved = (lambda g, q: g is not None and (
                    g > q + 0.01 if edge == "min" else g < q - 0.01))
                if ok and (moved(ge, e_s) or moved(gp, p_s)):
                    ce, cp = EDRX_CONFIRM[rat][edge], PTW_CONFIRM[edge]
                    r2 = point("edrx", "edrx", edge, ce, cp,
                               PROBE_REG_TIMEOUT_S, False) or {}
                    ok2, ge2 = answer(r2, "granted_edrx_s")
                    cyc.append((edrx_seconds(ce, rat), ge2))
                    ptw.append((ptw_seconds(cp, rat),
                                r2.get("granted_ptw_s") if ok2 else None))
                if ok:
                    _put(edrx, "cycle_" + edge, classify_edge(cyc, edge))
                    _put(edrx, "ptw_" + edge, classify_edge(ptw, edge))
                elif r.get("why") and not res.get("why"):
                    res["why"] = r["why"]
            edrx["why"] = res.get("why") or "unknown"
            if st["stop"] and st["why"] == "psm_disable_failed":
                edrx["why"] = "psm_disable_failed"
        # the eDRX phase ends with CFUN=0 (radio back on in probe_restore)
        modem.edrx_disable()
        modem.cfun_off()

    # --- ACT_LOW (11.05a): T3324 2 s, the LAST point, it SLEEPS -----------
    low_fail = None
    if rat in PROBE_PSM_RATS and not short:
        low_fail = _act_low_round(ctx, slot, rat, plmn0, gt, st, psm, msgs,
                                  skip, count_psm, drift_of, stop, answer)

    # --- only here is it safe to connect and send -------------------------
    store.arm("restore:%s" % rat)
    t_r = time.ticks_ms()
    log("C: probe_restore start")
    ok_r = modem.probe_restore(PROBE_REG_TIMEOUT_S)
    log("C: probe_restore %s in %d ms"
        % ("ok" if ok_r else "FAILED -- points go to pending",
           time.ticks_diff(time.ticks_ms(), t_r)))
    store.disarm()
    if not ok_r:
        d = getattr(modem, "last_restore_diag", None)
        msgs.append(fail_msg("C", slot, "restore_failed",
                             {"diag": d} if d else None))
    plmn1 = modem.registered_plmn()
    changed = bool(plmn1 and plmn0 and plmn1 != plmn0)
    if changed:
        # kept, but marked: the network changed during the series
        log("C: !! FINDING: network changed during the series %s -> %s"
            % (plmn0, plmn1))
        for m in msgs:
            m["plmn_changed"] = True
            m["plmn_after"] = plmn1
    if st["why"] in ("psm_disable_failed", "edrx_disable_failed"):
        msgs.append(fail_msg("C", slot, st["why"]))
    s = base_msg(slot, "range_summary")
    s["plmn"], s["rat"] = plmn0 or "unknown", rat
    if psm:
        s["psm"] = psm
    if edrx:
        s["edrx"] = edrx
    s["gates"] = gt
    if conf["points"] or conf["not_granted"] or conf["unconfirmed"] \
            or conf["psm_entered"]:
        s["confirm"] = conf
    s["run"] = {"points": st["n"],
                "t_s": round(time.ticks_diff(time.ticks_ms(), t0) / 1000.0, 1)}
    if st["why"]:
        s["run"]["stopped"] = st["why"]
    # F4: interrupted = repeated in the next slot of the combo (main.py)
    intr = None
    if st["why"] == "plmn_drift":
        intr = "plmn_drift"
    elif not ok_r:
        intr = "restore_failed"
    elif st["reg_to"] and not st["answered"]:
        intr = "reg_timeout"
    if low_fail:
        # ACT_LOW failed (it is off for the combo now): never an F4 repeat
        s["run"]["act_low_fail"] = low_fail
        if intr:
            log("C: %s after a failed ACT_LOW -- no repeat of C (F4)" % intr)
            s["run"]["not_repeated"] = intr
            intr = None
    if intr:
        s["run"]["interrupted"] = intr
    if e0 is not None:
        s["run"]["e_mj"] = round(meter.e_mj - e0, 1)
    if changed:
        s["plmn_changed"] = True
        s["plmn_after"] = plmn1
    msgs.append(s)
    msgs += revive_msgs(ctx, slot)
    modem.lock_target = None           # the restore is done, S4 ends here
    sent = tx.send_batch(msgs, "C", plmn=plmn0)
    log("C: done (%s/%s), %d registrations, sent %d of %d messages%s%s"
        % (plmn0, rat, st["n"], sent, len(msgs),
           "" if not st["why"] else " [stopped: %s]" % st["why"],
           "" if not intr else " [interrupted: %s -> again in the next "
           "slot]" % intr))
    if short:
        s["run"]["short"] = True
    if st.get("short_changed"):
        s["run"]["short_changed"] = True
    return {"ok": bool(psm or edrx), "summary": s, "plmn": plmn0,
            "points": st["n"], "plmn_changed": changed, "interrupted": intr,
            "short_changed": bool(st.get("short_changed"))}


def _act_low_round(ctx, slot, rat, plmn0, gt, st, psm, msgs, skip,
                   count_psm, drift_of, stop, answer):
    """ACT_LOW round of _ranges_c (11.05a): at most once per run of C, no
    retry. 2 s -> X; for 2 < X < 30 one confirmation one code below X (the
    same sleeping path). act_min_* of the summary come from the LOWEST valid
    point (the Active-30 values stay as act30_*). A closed gate sends no
    point (gates.act_low = False + act_low_why); a skipped combo or a series
    that cannot carry it sends a skipped point with why. Returns the why of
    a failure (the combo is then off for ACT_LOW_SKIP_S) or None."""
    modem = ctx["modem"]
    ok_g, why_g = gate_act_low(modem)
    gt["act_low"] = ok_g
    if why_g:
        gt["act_low_why"] = why_g
    if not ok_g:
        log("C: ACT_LOW gate closed (%s) -- no point" % why_g)
        return None
    key = "%s/%s" % (plmn0, rat)
    why = None
    if st["why"] in ACT_LOW_STOPS:
        why = st["why"]
    elif psm.get("why") == "not_granted":
        why = "not_granted"            # T1: the combo grants no PSM
    elif not st["answered"]:
        why = "no_answer"
    elif store.act_low_skip(key, cfg.ACT_LOW_SKIP_S):
        why = "act_low_skip"
    if why:
        log("C: ACT_LOW not run (%s)" % why)
        skip("psm_act", "min", ACT_LOW_REQ, ACT_LOW_REQ_S, why)
        msgs[-1]["act_low"] = True
        psm["act_low_why"] = why
        return None
    tau_b = enc_timer(ACT_MIN_TAU_FILL_S, T3412_UNITS)
    inact = ctx.get("inact_s")
    fail = [None]

    def low(act_b):
        store.arm("psm:%s:act_low/%s" % (rat, act_b))
        done = False
        try:
            r = act_low_point(ctx, tau_b, act_b, inact)
            done = True
        finally:
            if not done:
                # pitfall 142: an exception must not leave it asleep
                try:
                    store.act_low_skip_mark(key, "exception")
                except Exception:
                    pass
                _sleep_bailout(modem)
        store.disarm()
        st["n"] += 1
        if r.get("why") in ("ok", "no_psm") and not r.get("psm_entered"):
            if r.get("nw_granted") is False and r.get("qpsms_ok") \
                    and not r.get("timer_seen"):
                r["why"] = "not_granted"           # T1
            elif r.get("granted_src") == "unconfirmed":
                r["why"] = "grant_unconfirmed"     # T1b
        dr = drift_of(r)
        ng = r.get("why") in ("not_granted", "grant_unconfirmed",
                              "act_low_blind")
        m = probe_msg(slot, plmn0, rat, "psm_act", "min", act_b,
                      dec_timer(act_b, T3324_UNITS),
                      None if ng else r.get("granted_act_s"), r,
                      "plmn_drift" if dr else None)
        m["act_low"] = True
        msgs.append(m)
        if dr:
            m["inconclusive"] = True
            m["plmn_at_point"] = dr
            stop("plmn_drift")
        if r.get("reg_ok"):
            st["answered"] += 1
        count_psm(r)
        f = act_low_failed(r)
        if f and not fail[0]:
            fail[0] = f
            store.act_low_skip_mark(key, f)
        if r.get("why") == "psm_disable_failed":
            stop("psm_disable_failed")
        return r, dr

    r1, dr = low(ACT_LOW_REQ)
    ok1, g1 = answer(r1, "granted_act_s")
    psm["act_low_why"] = "plmn_drift" if dr else (
        r1.get("act_low_why") or r1.get("why") or "unknown")
    for k, sk in (("act_meas_s", "act_low_meas_s"),
                  ("wake_by", "act_low_wake_by"),
                  ("t_rel_s", "act_low_t_rel_s"),
                  ("t_to_psm_s", "act_low_t_to_psm_s")):
        if r1.get(k) is not None:
            psm[sk] = r1[k]
    if dr or not ok1 or g1 is None:
        log("C: ACT_LOW without a grant (%s) -- the Active-30 result stays"
            % psm["act_low_why"])
        return fail[0]
    psm["act_low_granted_s"] = g1
    below = prev_act_below(g1)
    g2 = None
    if ACT_LOW_REQ_S < g1 < ACT_FLOOR_S and below \
            and below[0] > ACT_LOW_REQ_S:
        ok_p = getattr(modem, "_pulse_ok", None)
        if fail[0] or st["stop"]:
            log("C: ACT_LOW confirmation not run (%s)"
                % (fail[0] or st["why"]))
        elif ok_p is not None and not ok_p("pwrkey"):
            log("C: ACT_LOW confirmation not run (pulse budget)")
            psm["act_low_conf_why"] = "pulse_budget"
        else:
            r2, dr2 = low(below[1])
            ok2, g2x = answer(r2, "granted_act_s")
            if ok2 and not dr2:
                g2 = g2x
            psm["act_low_conf_why"] = "plmn_drift" if dr2 else r2.get("why")
    c = classify_act_low(g1, below, g2)
    # the Active-30 round stays as act30_*, act_min_* = the lowest point
    for k in [k for k in psm if k.startswith("act_min_")]:
        psm["act30_" + k[8:]] = psm.pop(k)
    _put(psm, "act_min", c)
    log("C: Active min (ACT_LOW): %s" % (c,))
    return fail[0]


# =========================================================================
#  MODE P -- full profile of one combo (mode C inside)
# =========================================================================
def profile_p(ctx, slot):
    """Profile of the current combo. Order: registration + PDP ->
    inactivity N x -> mode C -> summary."""
    modem, meter, tx = ctx["modem"], ctx["meter"], ctx["tx"]
    log("P: network profile start (%s/%s)" % (slot["plmn"], slot["rat"]))
    # B1: "tried" at the START -- a crash inside P (WDT, exception) must
    # not start P again at once (26. 9.: C 3x in 6 h on 23001/nbiot); retry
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
    prof["inact"]["trigger"] = prim     # D4: no delta against VF CZ
    # D17: the radio is measured by now -- the QCSQ right after the
    # registration was -44 dBm on Cat-M (27.-29. 10., 3/3)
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

    # --- 3) mode C -- PSM and eDRX ranges ---------------------------------
    # the profile carries THE SAME blocks as range_summary (M5); ACT_LOW
    # sizes its watch by the inactivity of THIS run (11.05a)
    ctx["inact_s"] = prof["inact"].get("median_s")
    # D18: the last profile found no PSM and no eDRX -> C confirms it with
    # 2 points instead of the ladders (28. 10.: "quiet floor" on such a net)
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

    # --- 4) summary --------------------------------------------------------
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
    # D18: "no PSM, no eDRX" is an answer too (23001/catm ran P+C every day
    # 27.-29. 10. with the same result)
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
    # S2: through the queue first like the C batch -- a crash in the send
    # delays the profile, it does not lose it
    ok = tx.send_batch([prof], "P", plmn=prof.get("plmn")) == 1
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
    store.probed_add(prof["plmn"], prof["rat"], ok=good,
                     kind=kind if good else None)
    # F4: an interrupted C inside P runs again in the next slot (main.py)
    return {"ok": good, "plmn": prof["plmn"], "rat": prof["rat"],
            "c_ran": True, "c_interrupted": c.get("interrupted")}


# =========================================================================
#  MODE G -- position. Once a day; on failure a message + API.
# =========================================================================
def xtra_refresh(modem, rat):
    """Make sure a valid XTRA file exists. Returns the XTRA status dict
    (bg95.xtra_status). Without assistance one FAILED try costs ~285 J
    (with XTRA ~13 J). F6 (11.05): st["dl"] says what happened to the
    download -- 1. 10. a fix ran without XTRA and nobody knew why:
    {"dl_tried", "dl_ok", "dl_s", "why" (valid / rat / ok / no_urc /
    dl_err_<n> / still_old), "dur_min", "age_before_h"}."""
    if not XTRA_ENABLED:
        return {}
    st = modem.xtra_status()
    left = st.get("left_min")
    dl = {"dl_tried": False}
    if st.get("age_h") is not None:
        dl["age_before_h"] = st["age_h"]
    if st.get("dur_min") is not None:
        dl["dur_min"] = st["dur_min"]
    if left is not None and left >= XTRA_MIN_VALID_MIN:
        dl["why"] = "valid"
        st["dl"] = dl
        return st
    if rat not in XTRA_RATS:
        # 24 kB in the module's own 35 s over a narrow NB carrier: no
        log("G: XTRA not downloaded on %s, %s min left" % (rat, left))
        dl["why"] = "rat"
        st["dl"] = dl
        return st
    log("G: downloading XTRA (%s min left, threshold %d min)"
        % (left, XTRA_MIN_VALID_MIN))
    t0 = time.ticks_ms()
    st = modem.xtra_download(XTRA_DL_TIMEOUT_S)
    res = getattr(modem, "last_xtra_dl", None) or {}
    ok = (st.get("left_min") or 0) >= XTRA_MIN_VALID_MIN
    dl["dl_tried"] = True
    dl["dl_ok"] = ok
    dl["dl_s"] = round(time.ticks_diff(time.ticks_ms(), t0) / 1000.0, 1)
    if ok:
        dl["why"] = "ok"
    elif res.get("err") not in (0, None):
        dl["why"] = "dl_err_%s" % res["err"]
    elif res.get("urc") is None:
        dl["why"] = "no_urc"
    else:
        dl["why"] = "still_old"         # URC ok, the status did not change
    if st.get("dur_min") is not None:
        dl["dur_min"] = st["dur_min"]
    if not ok:
        log("G: XTRA not available (%s) -- fix without assistance"
            % dl["why"])
    st["dl"] = dl
    return st


def gnss_fix(modem, meter, rat):
    """Receiver on, wait for a fix, receiver off. Returns (fix, fail)."""
    xst = xtra_refresh(modem, rat)
    GNSS_STATE["xtra_dl"] = xst.get("dl")
    xtra_min = xst.get("left_min")
    xtra_ok = bool(xtra_min and xtra_min > 0)
    log("G: looking for a fix (timeout %d s, XTRA %s)..."
        % (GNSS_FIX_TIMEOUT_S, ("%d min" % xtra_min) if xtra_ok else "no"))
    e0 = meter.e_mj
    t0 = time.ticks_ms()
    if not modem.gnss_on(GNSS_CONFIG):
        log("G: receiver did not start")
        return None, {"why": "gnss_off"}
    sky = {}
    fix = None
    try:
        fix = modem.gnss_fix(GNSS_FIX_TIMEOUT_S)
        if fix is None:
            # read the sky BEFORE switching off (GSV stops after QGPSEND)
            try:
                sky = modem.gnss_sky()
            except Exception as e:
                log("G: GSV read failed:", e)
    finally:
        # ALWAYS off, even on error -- and VERIFIED (11.05b A5)
        off = modem.gnss_off()
        GNSS_STATE["off_t"] = time.ticks_ms()
    if not off.get("off_ok"):
        log("G: !! GNSS still ON after QGPSEND (%d reads)"
            % off.get("off_tries", 0))
    e_fix = round(meter.e_mj - e0, 1)
    t_try = round(time.ticks_diff(time.ticks_ms(), t0) / 1000, 1)
    GNSS_STATE["try_t"] = now_epoch()
    GNSS_STATE["in_window"] = True
    GNSS_STATE["e_mj"] += e_fix
    GNSS_STATE["xtra_min"] = xtra_min
    if fix is None:
        fail = {"t_try_s": t_try, "e_try_mj": e_fix, "xtra": xtra_ok}
        fail.update(sky)
        fail.update(off)
        # best_cn0 == 0 = the antenna receives nothing (indoors)
        if sky:
            fail["why"] = ("no_signal" if not sky.get("best_cn0")
                           else "weak_signal")
        else:
            fail["why"] = "timeout"
        GNSS_STATE["fail"] = fail
        GNSS_STATE["fails"] = GNSS_STATE.get("fails", 0) + 1
        log("G: no fix in %.0f s (%.0f mJ) -- seen %s sat, strong %s, best "
            "C/N0 %s dB-Hz (%d. failure in a row)"
            % (t_try, e_fix, sky.get("sats_view"), sky.get("sats_strong"),
               sky.get("best_cn0"), GNSS_STATE["fails"]))
        return None, fail
    fix["e_fix_mj"] = e_fix
    fix["src"] = "gnss"
    fix["xtra"] = xtra_ok
    fix.update(off)
    if fix.get("sats") is not None and fix["sats"] < GNSS_WEAK_SATS:
        # 4. 10.: 4 satellites, ~140 m off, altitude 131 m instead of ~300,
        # while hdop said 9 m -- kept, but flagged
        fix["fix_weak"] = True
    if xtra_ok and xst.get("age_h") is not None:
        fix["xtra_age_h"] = xst["age_h"]      # GNSS AN 2.2.9
    GNSS_STATE["fix"] = fix
    GNSS_STATE["fail"] = None
    GNSS_STATE["fails"] = 0
    GNSS_STATE["t"] = now_epoch()
    log("G: fix %.5f, %.5f (hdop %.1f, %s sat) in %.1f s, %.0f mJ, XTRA=%s"
        % (fix["lat"], fix["lon"], fix.get("hdop", -1), fix.get("sats", "?"),
           fix.get("t_fix_s", -1), e_fix, fix["xtra"]))
    return fix, None


def gnss_block(net=None, combo=None):
    """gnss block for telemetry, or None (no fix = no block: a zero would
    look like a position in the Gulf of Guinea). Only the position and its
    age (+ hdop: the bridge turns it into geo.acc_m). The fix details went
    out once in gnss_fix -- copied into 144 telemetries a day they were
    constants (sats, src, xtra, xtra_age_h). 11.05d D1: with the serving
    cell (net, combo) NO block after a move (MCC, or the TAC of this combo
    changed); a fix the cell cannot confirm only up to GNSS_BLOCK_MAX_AGE_S;
    cell_ok = the cell confirms it (the bridge takes it at any age)."""
    fix = GNSS_STATE["fix"]
    if not fix:
        return None
    w = gnss_where(net, combo) if net is not None else None
    if w is False:
        return None
    a = age_s(GNSS_STATE["t"])
    if not w and a is not None and a > GNSS_BLOCK_MAX_AGE_S:
        return None
    out = dict([(k, fix[k]) for k in ("lat", "lon", "hdop")
                if fix.get(k) is not None])
    if a is not None:
        out["age_s"] = a
    if w:
        out["cell_ok"] = True
    return out


def _geo():
    return {"cell": GNSS_STATE["cell"], "cells": GNSS_STATE["cells"],
            "moved": GNSS_STATE["moved"], "reloc_g": GNSS_STATE["reloc_g"]}


def _geo_save():
    store.gnss_save(GNSS_STATE["try_t"], GNSS_STATE["t"], GNSS_STATE["fix"],
                    _geo())


def gnss_where(net, combo):
    """D1: is the node where the fix was? True = the cell says so, False =
    it moved (remembered until the next fix), None = cannot tell. The TAC
    of a combo first seen after the fix is ADOPTED (at most one rotation
    round later -- a move in between shows on the next combo)."""
    cell = GNSS_STATE.get("cell")
    if not GNSS_STATE["fix"] or not cell:
        return None
    if GNSS_STATE["moved"]:
        return False
    plmn, tac = (net or {}).get("oper"), (net or {}).get("tac")
    if plmn and cell.get("plmn") and plmn[:3] != cell["plmn"][:3]:
        _moved("mcc %s -> %s" % (cell["plmn"][:3], plmn[:3]))
        return False
    if not plmn or not tac or not combo:
        return None
    old = GNSS_STATE["cells"].get(combo)
    if old is None:
        GNSS_STATE["cells"][combo] = tac
        _geo_save()
        return True
    if old != tac:
        _moved("tac %s %s -> %s" % (combo, old, tac))
        return False
    return True


def _moved(why):
    GNSS_STATE["moved"] = why
    GNSS_STATE["reloc_g"] = False
    log("G: the node MOVED (%s) -- no old position in the data, a new fix "
        "is due (D1)" % why)
    _geo_save()


def gnss_reloc_due(now=None):
    """D1: G due outside the 24 h period -- once per move, not sooner than
    GNSS_RELOC_MIN_S after the last try (border cells)."""
    if not (GNSS_STATE["fix"] and GNSS_STATE["moved"]) \
            or GNSS_STATE["reloc_g"]:
        return False
    now = now_epoch() if now is None else now
    t = GNSS_STATE.get("try_t") or 0
    return not t or now - t >= GNSS_RELOC_MIN_S or now < t


def _fix_cell(net, combo):
    """D1: a new fix -- its cell, the per-combo TACs start again."""
    GNSS_STATE["cell"] = dict([(k, v) for k, v in (
        ("plmn", net.get("oper")), ("tac", net.get("tac")),
        ("cellid", net.get("cellid")), ("combo", combo)) if v])
    GNSS_STATE["cells"] = {combo: net["tac"]} if net.get("tac") else {}
    GNSS_STATE["moved"] = None
    GNSS_STATE["reloc_g"] = False


def a_ref_add(combo, ia):
    if ia < A_REF_MIN_MA:
        return
    v = A_REF.setdefault(combo, [])
    v.append(round(ia, 1))
    del v[:-A_REF_N]


def a_ref_ma(combo, modem):
    """D9: the reference of a combo -- the median of its last clean A
    windows (>= 3), else the sliding mean of all A windows (S8)."""
    v = A_REF.get(combo) or []
    if len(v) >= 3:
        return median(v)
    r = getattr(modem, "i_ref_ma", None)
    return r if r is not None and r >= A_REF_MIN_MA else None


def idle_median(ctx, seconds):
    """D9: the median current (mA) of `seconds` of passive sampling at 10
    Hz in 0.5 s bins (UART read only, tick() per bin). None without
    samples. Small bins of its own -- never the pool (D10)."""
    modem, meter = ctx["modem"], ctx["meter"]
    b = sleepdet.Bins(500, int(seconds * 2) + 4, pool=False)
    t0 = time.ticks_ms()
    while True:
        el = time.ticks_diff(time.ticks_ms(), t0)
        if el >= seconds * 1000:
            break
        try:
            if b.add(el, meter.sample() * 1000.0):
                tick()
                modem.urc_lines()
        except Exception:
            pass
        time.sleep_ms(100)
    b.close()
    return sleepdet.bins_median(b)


def gnss_leak_diag(modem):
    """D9: what the module says about GNSS / XTRA / radio (GNSS AN
    2.2.1.10-13, 2.2.2, 2.2.7-8) -- raw, short, once per suspicion."""
    out = []
    for c in GLEAK_DIAG:
        r = modem.at(c, wait=0.5, expect=None) or "-"
        a = " ".join(r.replace("OK", "").replace("+QGPSCFG: ", "").split())
        out.append(a[:40])
    return "|".join(out)[:GLEAK_DIAG_B]


def gnss_leak_check(ctx, combo, src, i_now=None):
    """D9: GNSS left drawing current while AT+QGPS? says 0 (TMCZ Cat-M after
    G, 4., 16. and 28. 10.: +54 mA for 90 min, ~1.5 kJ). The idle median
    against the combo reference; above it by GNSS_LEAK_MA: diagnostics,
    QGPSEND again, then a CFUN cycle (~4 J). The result goes into the next
    telemetry (ops.gnss_leak2, leak_*). Returns it or None."""
    modem = ctx["modem"]
    ref = a_ref_ma(combo, modem)
    if ref is None:
        return None
    modem.wait_rrc_idle(30)
    i0 = idle_median(ctx, GNSS_LEAK_WATCH_S) if i_now is None else i_now
    if i0 is None or i0 - ref <= GNSS_LEAK_MA:
        log("%s: GNSS leak check: idle %s mA, reference %.1f mA -- ok"
            % (src.upper(), i0, ref))
        return None
    r = {"src": src, "ma": round(i0 - ref, 1), "ref_ma": round(ref, 1),
         "diag": gnss_leak_diag(modem)}
    GNSS_STATE["leaks2"] += 1
    log("%s: !! GNSS leak by the current: %.1f mA over the reference (QGPS? "
        "says off) -> QGPSEND again (D9)" % (src.upper(), i0 - ref))
    modem.gnss_off()
    i1 = idle_median(ctx, GNSS_LEAK_RECHECK_S)
    if i1 is not None and i1 - ref <= GNSS_LEAK_MA:
        r["fix"] = "qgpsend"
    else:
        log("%s: !! still %.1f mA over -> CFUN cycle" % (src.upper(),
                                                         (i1 or 0) - ref))
        modem.cfun_cycle()
        modem.wait_reg(60)
        modem.activate_pdp()
        modem.wait_rrc_idle(30)
        i1 = idle_median(ctx, GNSS_LEAK_RECHECK_S)
        r["fix"] = "cfun" if (i1 is not None and
                              i1 - ref <= GNSS_LEAK_MA) else "none"
    r["ma_after"] = round((i1 or 0) - ref, 1)
    log("%s: GNSS leak: fix %s, %.1f mA over after it"
        % (src.upper(), r["fix"], r["ma_after"]))
    GNSS_STATE["leak"] = r
    return r


def gnss_restore():
    """Last try and fix from health.json -- call once at start. Without it
    every restart would spend a GNSS try (tens of mA for up to 2 min)."""
    g = store.gnss_load()
    if g.get("try_t"):
        GNSS_STATE["try_t"] = g["try_t"]
    if g.get("fix") and g.get("t"):
        GNSS_STATE["fix"] = dict(g["fix"])
        GNSS_STATE["t"] = g["t"]
        geo = g.get("geo") or {}          # D1: the cell of the fix
        GNSS_STATE["cell"] = geo.get("cell")
        GNSS_STATE["cells"] = dict(geo.get("cells") or {})
        GNSS_STATE["moved"] = geo.get("moved")
        GNSS_STATE["reloc_g"] = bool(geo.get("reloc_g"))


def gnss_g(ctx, slot):
    """Measure the position and send gnss_fix. Rules: once a day; no RAT
    switch (planned into a Cat-M slot); on failure the message still goes
    and QuecLocator is tried."""
    modem, meter, tx = ctx["modem"], ctx["meter"], ctx["tx"]
    log("G: position (%s/%s)" % (slot["plmn"], slot["rat"]))
    meter.reset()
    msg = base_msg(slot, "gnss_fix")
    net = label_msg(modem, slot, msg)
    rat = msg["rat"]
    combo = "%s/%s" % (msg["plmn"], rat)
    if GNSS_STATE["moved"]:
        GNSS_STATE["reloc_g"] = True      # D1: once per move
        msg["reloc"] = GNSS_STATE["moved"]
    tried = False

    fix, fail = None, None
    if not cfg.GNSS_ENABLED:
        fail = {"why": "gnss_disabled"}
    elif GNSS_RATS and rat not in GNSS_RATS:
        log("G: no fix on %s (shared Rx chain) -> API directly" % rat)
        GNSS_STATE["try_t"] = now_epoch()
        fail = {"why": "rat_no_gnss", "rat": rat}
    else:
        tried = True
        fix, fail = gnss_fix(modem, meter, rat)

    if fix:
        msg["gnss"] = dict(fix)
        msg["gnss"]["rat_used"] = rat
        _fix_cell(net, combo)
    else:
        if fail:
            msg["gnss_fail"] = dict(fail)
            msg["gnss_fail"]["rat_used"] = rat
        if cfg.QLBS_ENABLED:
            log("G: no fix -> trying QuecLocator (cell position)")
            q = modem.qlbs(cfg.QLBS_TIMEOUT_S, cfg.QLBS_TOKEN)
            if q.get("lat") is not None:
                msg["gnss"] = q
                msg["gnss"]["rat_used"] = rat
                GNSS_STATE["fix"] = dict(q)
                GNSS_STATE["t"] = now_epoch()
                GNSS_STATE["fails"] = 0
                _fix_cell(net, combo)
            else:
                msg["qlbs_fail"] = q

    GNSS_STATE["in_window"] = False
    GNSS_STATE["e_mj"] = 0.0
    _geo_save()
    xd = GNSS_STATE.pop("xtra_dl", None)
    if xd:
        msg["xtra_dl"] = xd               # F6
    msg["pwr"] = meter.stats()
    ok, _ = tx.send(msg, "G")
    log("G: %s, cost %.0f mJ in %.0f s"
        % ("position sent" if msg.get("gnss") else "no position",
           msg["pwr"]["e_mj"], msg["pwr"]["win_s"]))
    if xd and xd.get("why") not in ("valid", "ok"):
        gnss_late_check(modem)
    GNSS_STATE["off_t"] = None
    if tried:
        # D9: the engine ran -- is its current really gone? (60 s idle)
        try:
            gnss_leak_check(ctx, combo, "g")
        except Exception as e:
            log("G: leak check failed: %r" % (e,))
    meter.reset()                       # the leak check is not A's energy
    return {"ok": bool(msg.get("gnss")), "sent": ok}


def gnss_late_check(modem):
    """11.05b A5: after a G whose XTRA was not valid, AT+QGPS? once more
    GNSS_LATE_CHECK_S after QGPSEND -- the module may download XTRA after
    our QGPSEND and start the engine by itself (4. 10., GNSS AN 3.5.3).
    Found ON = QGPSEND (verified) and a leak counted (ops.gnss_leak)."""
    t = GNSS_STATE.get("off_t")
    if t is None:
        return None
    left = GNSS_LATE_CHECK_S - time.ticks_diff(time.ticks_ms(), t) / 1000.0
    if left > 0:
        log("G: XTRA not valid -- AT+QGPS? again in %.0f s" % left)
        _nap(left)
    if modem.gnss_state() != 1:
        return False
    o = modem.gnss_off()
    GNSS_STATE["leaks"] += 1
    log("G: !! the module started GNSS by itself after QGPSEND (XTRA "
        "autostart) -> QGPSEND (off %s), leak %d"
        % (o.get("off_ok"), GNSS_STATE["leaks"]))
    return True
