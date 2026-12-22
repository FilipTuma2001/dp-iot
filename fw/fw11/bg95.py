# bg95.py -- AT layer and the BG95-M3 modem (NB-IoT + Cat-M), FW 11.04.
#
# Rules that shaped this file (details in CLAUDE.md pitfalls):
#   - registration is DETECTED from the +CEREG URC, a query is a fallback
#     (a query flushes the UART and used to drop the URC we waited for);
#   - PSM probing: nothing between registration and disable, radio off at
#     once (an unpowered radio cannot enter PSM);
#   - a DEAF module is revived where the deafness is detected (revive());
#   - eDRX/PTW use different tables for NB-S1 and WB-S1 (always pass rat);
#   - bg95 never touches flash: callers (main/modes) persist state;
#   - every read takes only what uart.any() reports, no wait (S1, 11.04);
#     every wait ticks at least each TICK_MS.
from machine import UART, Pin, RTC
import time

import config as cfg
import util

T3412_UNITS = [(2, '011'), (30, '100'), (60, '101'), (600, '000'),
               (3600, '001'), (36000, '010'), (1152000, '110')]
T3324_UNITS = [(2, '000'), (60, '001'), (360, '010')]

# eDRX cycle (3GPP TS 24.008 tab. 10.5.5.32): same code, different time.
EDRX_NB = {'0010': 20.48, '0011': 40.96, '0101': 81.92, '1001': 163.84,
           '1010': 327.68, '1011': 655.36, '1100': 1310.72, '1101': 2621.44,
           '1110': 5242.88, '1111': 10485.76}
EDRX_WB = {'0000': 5.12, '0001': 10.24, '0010': 20.48, '0011': 40.96,
           '0100': 61.44, '0101': 81.92, '0110': 102.4, '0111': 122.88,
           '1000': 143.36, '1001': 163.84, '1010': 327.68, '1011': 655.36,
           '1100': 1310.72, '1101': 2621.44, '1110': 2621.44, '1111': 2621.44}
# PTW step: 2.56 s NB-S1, 1.28 s WB-S1.
PTW_STEP = {"nbiot": 2.56, "catm": 1.28}
# Codes where the Quectel eDRX AN and 3GPP disagree (flag them, pitfall 88).
EDRX_AMBIG = {"catm": ("1110", "1111"),
              "nbiot": ("0000", "0001", "0100", "0110", "0111", "1000")}
# C/N0 above which a navigation message can be decoded.
STRONG_CN0 = 30
# AcT-type for AT+CEDRXS / AT+QPTWEDRXS: 4 = WB-S1 (Cat-M), 5 = NB-S1.
EDRX_ACT_TYPE = {"catm": 4, "nbiot": 5}

# --- mode C: request codes (bits written directly, a typo in seconds hides)
# There is NO "max" TAU edge any more (the old one was 320 h x 31 = 413
# days) and no 2 s Active edge: see the M0 caps below.
PSM_TAU_EDGE = {"min": "01100001"}     # 2 s x 1, the smallest request
PSM_ACT_EDGE = {"max": "01011111"}     # 6 min x 31 = 11160 s, table max
TAU_MAX_START = "11000010"     # 320 h x 2 = 2 304 000 s = 26.7 d ("27 d")
TAU_MAX_CONFIRM = "11000011"   # 320 h x 3 = 3 456 000 s = 40 d
TAU_MAX_CEIL_S = 3456000       # the firmware NEVER requests more (M0)
TAU_MAX_FALLBACK = "01011111"  # 10 h x 31 = 1 116 000 s (gate closed)
TAU_FALLBACK_CEIL_S = 1116000  # highest value without the 320 h unit
ACT_MIN_REQ = "00001111"       # 2 s x 15 = 30 s -- never less (M0)
ACT_MIN_CONFIRM = "00100001"   # 1 min x 1 = 60 s, ANOTHER unit
ACT_FLOOR_S = 30               # no T3324 request below this, ever --
#                                for a point that is CLOSED before it can
#                                sleep (the race of 11.03-11.05)
# ACT_LOW (11.05a): 2 s x 1, the lowest non-zero T3324 (GPRS Timer 2). It
# never races: the point is LEFT to sleep and woken by PWRKEY (modes).
# "00000000" (0 s) is not sent -- BG95 and network behaviour unverified.
ACT_LOW_REQ = "00000001"
# On WB-S1 codes 1101-1111 all mean 2621.44 s; 1101 is the unambiguous max.
EDRX_EDGE = {"nbiot": {"min": "0010", "max": "1111"},
             "catm": {"min": "0000", "max": "1101"}}
# confirmation codes one step inside the table (M4)
EDRX_CONFIRM = {"nbiot": {"min": "0011", "max": "1110"},
                "catm": {"min": "0001", "max": "1100"}}
PTW_EDGE = {"min": "0000", "max": "1111"}
PTW_CONFIRM = {"min": "0001", "max": "1110"}
PROBE_PARAMS = ("psm_tau", "psm_act", "edrx_cycle", "edrx_ptw")

# AT+QPSMCFG=<threshold>,<PSM_version>; bit 2 (4) = Rel-12 PSM with
# context retention (pitfall 74). Written once at init when different.
PSM_CFG_THRESHOLD_S = 20
PSM_VERSION_REL12 = 4

# +QPSMTIMER is reported when T3324 starts, i.e. at RRC release (QCFG manual
# 3.1.1.9). Waiting for it is allowed only when the GRANTED Active Time is
# at least this long: after the URC the rest of the window is >= 30 s.
PSM_TIMER_MIN_ACT_S = 60

RAT_MODES = {"catm": 0, "nbiot": 1, "both": 2}      # AT+QCFG="iotopmode"
MODE_RAT = {0: "catm", 1: "nbiot", 2: "both"}
# <AcT> in +COPS: 8 = eMTC, 9 = NB-IoT (7 = E-UTRAN, some FW for Cat-M).
ACT_RAT = {7: "catm", 8: "catm", 9: "nbiot"}
# <AcT> for AT+COPS=1,2,"<plmn>",<AcT> -- a manual lock carries the RAT.
RAT_ACT = {"catm": 8, "nbiot": 9}

# PWRKEY pulse windows (HW design V1.3): power-on 500-1000 ms (3.6.1),
# power-down 650-1500 ms (3.6.2.1), reset 2000-3800 ms (3.7). A width out
# of its window makes the result INVALID (pitfall 86).
PULSE_OK_MS = (500, 650)
RESET_OK_MS = (2000, 3800)
RESET_MAX_MS = 3800            # own hard cap; PWRKEY_MAX_MS stays 1500

# UART TX (measured 26. 9., bench_1103a t1): ONE UART.write() takes at most
# 2081 B (txbuf 2048 + FIFO 32 + 1) and drops the rest SILENTLY. Everything
# goes through _write_all(): a loop on the returned count (Z1).
WRITE_CHUNK_B = 256
UART_MS_PER_B = 0.087          # 10 bits at 115200 Bd
# AT+QMTPUB (MQTT AN 3.2.8): after '>' the input ends with Ctrl+Z (send)
# or Esc (cancel), at most 4096 B at a time. A lost Ctrl+Z leaves the
# module in '>' swallowing every AT (Z2) -- Esc brings it back.
QMTPUB_MAX_B = 4096
CTRL_Z = b"\x1a"
ESC = b"\x1b"
# AT+CFUN (AT manual 2.22): maximum response time 15 s. 11.03 waited a
# fixed 5 s and never checked; 11.03b verifies by AT+CFUN? (B2).
CFUN_WAIT_S = 5
CFUN_MAX_S = 15
# B7: one AT answer in the diagnostics of a failed registration
DIAG_TXT_B = 80
DIAG_QENG_B = 120              # F5: one +QENG servingcell line is ~100 B
PUB_PROMPT_S = 10
PUB_RESULT_S = 30              # <pkt_timeout> 5 s x <retry_times> 3 = 15 s
# URCs that end without a newline: matched on the unfinished tail too.
PROMPTS = (">", "CONNECT")
URC_TAIL_B = 512               # kept of an unfinished line (U4)
# S1 (11.04): every read takes only what is WAITING (uart.any()). A read
# without a size returns after `timeout` (300 ms) of SILENCE: +300 ms on
# every empty read ("prompt 610 ms", pitfall 120) and no return at all
# while bytes keep coming -> no tick() -> watchdog (hypothesis, 29. 9.).
RX_CAP_B = 1024                # one read
RX_ITER_B = 2048               # reads in one poll step, then tick()
AT_BUF_B = 4096                # an AT answer (its tail): a stream is bounded
POLL_MS = 10                   # read resolution of the waits
TICK_MS = 100                  # tick() at least this often (S1 test: 500)
# S5/S8: URC of the module falling asleep (QCFG "psm/urc", seen 29. 9.)
PSM_DOWN = b"PSM POWER DOWN"
# S6/S8: a PSM module draws >= this much less than awake (17.3 vs 47-56 mA
# on the dev kit, pitfall 121) -- a DIFFERENCE, not a level (pitfall 95)
PSM_DROP_MA = 10
PSM_QUIET_S = 20               # current window inside a PSM point (S6)
EPOCH_VALID = util.EPOCH_VALID  # RTC below 2025-01-01 = not set (F1)
# S5: after RDY the AT is tried AT ONCE, but for this long after the pulse
# (bench 29. 9.: the answer 11.3-11.5 s after a 550 ms wake from PSM, 16 s
# after RESET_N 2.5 s -- RDY comes earlier than the first answer)
WAKE_ANSWER_S = 20
RESET_ANSWER_S = 25
# 11.05c A1 (pitfall 149): with a legacy T3412 (decihours, VF Cat-M) the
# +CEREG of n=4 is blind -- the registration is then asked by AT+CGATT?
# this often (ACT_LOW: CFUN=1 -> PSM in ~10 s, the release at ~8 s)
BLIND_POLL_S = 0.5
STEP6_B = 400                  # A3: the trace of step 6/6 kept per point
# 11.05d D11: a RDY / APP RDY within this long after OUR pulse, CFUN=1,1,
# power-on or start is expected; any other is a module restart (24. 10.:
# 3 cold starts on the desk, the first TX after a quiet spell, vbus 4.19 V)
RDY_EXPECT_S = 60
APP_RDY_SAME_S = 30            # APP RDY this soon after a RDY = one boot
BOOT_WAIT_S = 15               # D12: APP RDY after a RDY seen in an answer
BOOT_TOKENS = ("RDY", "+CPIN:", "+QUSIM:", "+CFUN:", "SMS DONE")
# D6/D8: +QMTRECV / +QMTSTAT booked by EVERY read (a C2D can come in any
# wait; wait_urc() drops the rest of a read, K21 B5)
MQ_RX_N = 8
MQ_LINE_B = 420                # a C2D line: topic ~250 B + props + payload
READ_LINES_N = 24              # read_lines(): complete lines kept
QCSQ_TRIES_S = 1.0             # D17: 1 s between the QCSQ tries


def enc_timer(seconds, units):
    for base, bits in units:
        if seconds % base == 0 and 0 < seconds // base <= 31:
            return bits + "{:05b}".format(seconds // base)
    for base, bits in units:
        v = min(31, max(1, round(seconds / base)))
        if v * base >= seconds or (base, bits) == units[-1]:
            return bits + "{:05b}".format(v)


def t3412_ext_ok(s):
    """Can s be written in GPRS Timer 3 (T3412-ext, 3GPP TS 24.008
    10.5.7.4a): one of the units 2 s / 30 s / 1 min / 10 min / 1 h / 10 h /
    320 h x 0-31? 11.05c A1: VF Cat-M grants decihours (2160, 5760, 6120,
    6480 s) that only the legacy T3412 holds -- then CEREG n=4 is blind
    (12 of 12 points, K19/K20). None for None."""
    if s is None:
        return None
    if s == 0:
        return True
    for base, _b in T3412_UNITS:
        if s % base == 0 and s // base <= 31:
            return True
    return False


def dec_timer(bits, units):
    if not bits or len(bits) != 8 or bits[:3] == '111':
        return None
    for base, b in units:
        if b == bits[:3]:
            return int(bits[3:], 2) * base
    return None


def tau_encodable(ceil_s=TAU_MAX_CEIL_S):
    """All T3412 values (unit x 1..31) up to ceil_s: sorted [(s, bits)].
    A value encodable in several units gets the largest unit."""
    seen = {}
    for base, ub in sorted(T3412_UNITS, reverse=True):
        for n in range(1, 32):
            s = base * n
            if s > ceil_s:
                break
            if s not in seen:
                seen[s] = ub + "{:05b}".format(n)
    return sorted(seen.items())


def enc_exact(s, units=None):
    """Bits encoding s EXACTLY (largest unit), or None."""
    for base, ub in sorted(units or T3412_UNITS, reverse=True):
        if s % base == 0 and 0 < s // base <= 31:
            return ub + "{:05b}".format(s // base)
    return None


def next_tau_above(s, ceil_s=TAU_MAX_CEIL_S):
    """Smallest encodable T3412 value > s (<= ceil_s): (s, bits) or None."""
    for v, b in tau_encodable(ceil_s):
        if v > s:
            return v, b
    return None


def prev_tau_below(s):
    """Largest encodable T3412 value < s: (s, bits) or None."""
    out = None
    for v, b in tau_encodable(max(s, 1)):
        if v < s:
            out = (v, b)
    return out


def prev_act_below(s):
    """Largest encodable T3324 value < s: (s, bits) or None (ACT_LOW
    confirmation one code below a clamp, pitfall 101)."""
    out = None
    for base, ub in sorted(T3324_UNITS, reverse=True):
        for n in range(1, 32):
            v = base * n
            if v < s and (out is None or v > out[0]):
                out = (v, ub + "{:05b}".format(n))
    return out


def tau_unit_min_bits():
    """Value 1 in each T3412 unit except 320 h: [(step_s, bits)] -- used to
    characterise a "variable" network with the remaining budget."""
    return [(base, bits + "00001") for base, bits in T3412_UNITS
            if base != 1152000]


def edrx_seconds(bits, rat="nbiot"):
    """4-bit eDRX cycle code -> seconds for the RAT."""
    return (EDRX_NB if rat == "nbiot" else EDRX_WB).get(bits)


def ptw_seconds(bits, rat="nbiot"):
    """4-bit PTW code -> seconds for the RAT."""
    try:
        return round((int(bits, 2) + 1) * PTW_STEP.get(rat, 2.56), 2)
    except (ValueError, TypeError):
        return None


# Scale ends are saturation codes, not measurements (3GPP TS 36.133).
def valid_rsrp(v):
    return v is not None and -141 < v < -44


def valid_rsrq(v):
    """RSRQ: upper -3 dB is saturation; the extended range reaches -34 dB
    (Rel-11+, common on NB-IoT), so -21 is NOT the lower limit."""
    return v is not None and -34 < v < -3


def clamp_of(req_s, granted_s, tol=0.01):
    """How the network treated a request: up / down / exact / rejected."""
    if granted_s is None:
        return "rejected"
    if req_s is None:
        return "unknown"
    d = granted_s - req_s
    if d > tol:
        return "up"
    if d < -tol:
        return "down"
    return "exact"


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


def psm_timer_of(line):
    """"+QPSMTIMER: <TAU_timer>,<T3324_timer>" (seconds) -> (tau, act)."""
    try:
        p = line.split(":", 1)[1].split(",")
        return int(p[0].strip()), int(p[1].strip())
    except (IndexError, ValueError):
        return None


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
    answer carries them (F5), else (stat, None, None)."""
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


class BG95:
    def __init__(self, tx=0, rx=1, log=print, tick=None, sample=None):
        self._tx, self._rx = tx, rx
        self._uart_open()
        self.log = log
        # tick() runs during every blocking wait (current sampling, watchdog)
        # -- without it the energy of a transmission would be missing.
        self.tick = tick
        self.sample = sample          # current in A (revive evidence)
        self.revive_log = []          # revive results not reported yet
        # S7: pulse times per kind (ticks_ms), loaded from / saved through
        # the caller's hooks -- bg95 never touches flash
        self._pl = {"pwrkey": [], "reset": []}
        self.pulse_save = None        # callable(dict kind -> [epoch]) or None
        self.rate_limited = False     # a revive/boot pulse was refused (S7)
        self.last_revive = None
        self.last_psm_timer = None    # (tau_s, act_s, ticks_ms) of +QPSMTIMER
        # S5/S8: what ANY read saw (_rx_seen)
        self._rx_line = b""
        self._tick_at = time.ticks_ms()
        self.psm_down_at = None       # ticks_ms of the last PSM POWER DOWN
        self.answer_at = None         # ticks_ms of the last OK / ERROR
        self._ln = 0                  # lines seen; ORDER of the two above
        self.psm_down_n = self.answer_n = None
        self.rrc_rel_at = None        # ticks_ms of the last +QCSCON: 1,0
        # 11.05c A1: CEREG n=4 blind in the running point, its raw answer
        # (once per point); A3: the trace of step 6/6 (None = off)
        self.cereg_blind = False
        self._blind_diag_done = False
        self._cereg_raw = None
        self._trace = None
        self.last_cereg_urc = None    # (act_s, tau_s, ticks_ms) from +CEREG
        self.reg_seen_at = None       # ticks_ms of a +CEREG <stat> 1/5
        # S6/S8: reference currents (mA): sliding mean of cycle A (modes)
        # and the mean right before the running PSM point
        self.i_ref_ma = None
        self._i_point_ma = None
        self.lock_target = None       # S4: (plmn, rat) of the running mode C
        # F3 (11.05): radio state from the LAST verified AT+CFUN (None =
        # unknown) and "eDRX provably off" since the last request
        self.radio_is_on = None
        self._edrx_off_ok = False
        self.reg_lost_at = None       # ticks_ms of a +CEREG <stat> 0/2 (E5)
        self._urc_tail = ""           # urc_lines(): unfinished line
        # 11.05d D11: module restarts nobody asked for (ops.mdm_rdy)
        self.mdm_rdy_n = 0
        self.mdm_rdy_at = None        # crumb of the last one ("A/qmtopen")
        self.need_init = False        # init() due at the next safe point
        self._rdy_last = None
        self.expect_rdy()             # the start: the module may boot now
        self.mq_rx = []               # D8: (ticks, b"+QMTRECV: ...")

    def _uart_open(self):
        self.uart = UART(0, baudrate=115200, tx=Pin(self._tx),
                         rx=Pin(self._rx), timeout=300, rxbuf=2048,
                         txbuf=2048)

    # ---------- basic AT ----------
    def _tick_now(self):
        self._tick_at = time.ticks_ms()
        if self.tick:
            try:
                self.tick()
            except Exception:
                pass            # measuring must not break communication

    def _sleep(self, seconds):
        """Wait in 100 ms steps with tick() in between."""
        end = time.ticks_add(time.ticks_ms(), int(seconds * 1000))
        while True:
            left = time.ticks_diff(end, time.ticks_ms())
            if left <= 0:
                return
            time.sleep_ms(left if left < 100 else 100)
            self._tick_now()

    def _pause(self, ms=POLL_MS):
        """One poll step of a wait: sleep `ms`, tick() when TICK_MS passed."""
        while ms > 0:
            step = ms if ms < TICK_MS else TICK_MS
            time.sleep_ms(step)
            ms -= step
            if time.ticks_diff(time.ticks_ms(), self._tick_at) >= TICK_MS:
                self._tick_now()

    def _rd(self, cap=RX_CAP_B):
        """S1: the bytes WAITING in the RX buffer, at most cap -- never a
        wait. Everything read passes _rx_seen() (URC bookkeeping)."""
        try:
            n = self.uart.any()
        except Exception:
            n = 0
        if not n:
            return b""
        d = self.uart.read(min(n, cap)) or b""
        if d:
            self._rx_seen(d)
        return d

    def _rx_all(self, limit=RX_ITER_B):
        """What is waiting now, up to `limit` bytes (a stream cannot keep a
        caller away from tick())."""
        out = b""
        while len(out) < limit:
            d = self._rd()
            if not d:
                break
            out += d
        return out

    def _drain(self):
        """Discard what is waiting before a command (a stale URC is not an
        answer). Bounded and without a wait; URCs are still booked."""
        return len(self._rx_all(AT_BUF_B))

    def _rx_seen(self, d):
        """S5/S8 bookkeeping of EVERY read: the last OK/ERROR (the module
        answered), PSM POWER DOWN, +QPSMTIMER and +CEREG with PSM timers --
        a URC that fell into a flush before a command is not lost."""
        lines = (self._rx_line + d).split(b"\n")
        self._rx_line = lines.pop()[-URC_TAIL_B:]
        now = time.ticks_ms()
        for ln in lines:
            s = ln.strip()
            if not s:
                continue
            self._ln += 1
            if s == b"OK" or b"ERROR" in s:
                self.answer_at, self.answer_n = now, self._ln
            elif PSM_DOWN in s:
                self.psm_down_at, self.psm_down_n = now, self._ln
            elif s.startswith(b"+QPSMTIMER:"):
                pt = psm_timer_of(s.decode("utf-8", "ignore"))
                if pt:
                    self.last_psm_timer = (pt[0], pt[1], now)
            elif s == b"RDY" or s == b"APP RDY":
                self._rdy_line(s, now)                    # D11
            elif s.startswith(b"+QMTRECV:") or s.startswith(b"+QMTSTAT:"):
                self.mq_rx.append((now, s[:MQ_LINE_B]))   # D8
                del self.mq_rx[:-MQ_RX_N]
            elif s.startswith(b"+QCSCON:") \
                    and s.replace(b" ", b"").endswith(b"1,0"):
                # RRC release (T3324 starts). The FIRST one after a reset
                # (None): the point of ACT_LOW, the TX of cycle A (A6)
                if self.rrc_rel_at is None:
                    self.rrc_rel_at = now
            elif s.startswith(b"+CEREG:"):
                txt = s.decode("utf-8", "ignore")
                st = cereg_stat(txt)
                if st in ("1", "5"):
                    self.reg_seen_at = now
                elif st in ("0", "2"):
                    self.reg_lost_at = now     # E5: an attach after a wake
                g = cereg_timers(txt)
                if g:
                    self.last_cereg_urc = (g["granted_act_s"],
                                           g["granted_tau_s"], now)

    def expect_rdy(self, seconds=RDY_EXPECT_S):
        """D11: we are about to make the module boot (pulse, CFUN=1,1,
        power-on, start) -- its RDY is not an event."""
        self._rdy_ok_until = time.ticks_add(time.ticks_ms(),
                                            int(seconds * 1000))

    def _rdy_line(self, s, now):
        """D11: a RDY nobody asked for = the module restarted by itself
        (brown-out?). Counted once per boot, init() at the next safe
        point (after_rdy): QCSCON, CEREG=4 and the SSL/MQTT settings are
        gone (24. 10.: no QCSCON -> cut tails in the bench)."""
        if time.ticks_diff(self._rdy_ok_until, now) > 0:
            return
        if s == b"APP RDY" and self._rdy_last is not None and \
                time.ticks_diff(now, self._rdy_last) < APP_RDY_SAME_S * 1000:
            return
        self._rdy_last = now
        self.mdm_rdy_n += 1
        self.mdm_rdy_at = util.crumb_now()
        self.need_init = True
        self.log("!! module restarted (unsolicited %s) during %s"
                 % (s.decode(), self.mdm_rdy_at))

    def after_rdy(self):
        """D11: the init of a revive after an unsolicited restart -- at a
        safe point (start of A, before QMTOPEN). True when it ran."""
        if not self.need_init:
            return False
        self.need_init = False
        self.log("  module restarted -> init, registration, PDP, SSL/MQTT")
        self.init(pulse=False)
        self.wait_reg(30)
        if not self.pdp_active():
            self.activate_pdp()
        if getattr(self, "_ca", None):
            self.tls_setup(self._ca)
        return True

    def _write_all(self, data):
        """Write ALL of data: 256 B chunks in a loop on the RETURNED count
        (one write() takes 2081 B and drops the rest, Z1). Gives up after
        twice the line time + 0.5 s. Returns the bytes written."""
        if isinstance(data, str):
            data = data.encode()
        n, done = len(data), 0
        limit_ms = int(n * UART_MS_PER_B * 2) + 500
        t0 = time.ticks_ms()
        while done < n:
            w = self.uart.write(data[done:done + WRITE_CHUNK_B]) or 0
            done += w
            if done >= n or time.ticks_diff(time.ticks_ms(), t0) > limit_ms:
                break
            if w == 0:
                self._sleep(0.01)          # TX buffer full: let it drain
        if done < n:
            self.log("!! UART wrote %d of %d B" % (done, n))
        return done

    def _esc(self):
        """Esc (0x1B): cancels a '>' input (MQTT AN 3.2.8: "tap Esc to
        cancel"); harmless in command mode (bench t4). True when the
        module answered OK = it WAS stuck in '>' (Z2)."""
        self._drain()
        self.uart.write(ESC)
        self._sleep(0.3)
        r = self._rx_all()
        return bool(r) and b"OK" in r

    def _answer(self, timeout_s, poll_ms=POLL_MS):
        """S1: read the answer in pieces until the FINAL line (OK/ERROR --
        "OK" can be part of an operator name) or timeout_s. The buffer keeps
        its last AT_BUF_B bytes. Returns the text ("" = nothing)."""
        buf = b""
        t0 = time.ticks_ms()
        while True:
            d = self._rx_all()
            if d:
                buf = (buf + d)[-AT_BUF_B:]
                if b"\r\nOK" in buf or b"ERROR" in buf:
                    break
            if time.ticks_diff(time.ticks_ms(), t0) >= timeout_s * 1000:
                break
            self._pause(poll_ms)
        return buf.decode("utf-8", "ignore")

    def at(self, cmd, wait=0.8, expect="OK", quiet=True):
        """AT command; `wait` is the LONGEST wait (S1: 11.03b always waited
        all of it and then read once)."""
        self._drain()
        t0 = time.ticks_ms()
        self._write_all(cmd + "\r")
        resp = self._answer(wait)
        if self._trace is not None:
            self._trace_add(cmd, t0, resp)
        if not quiet:
            self.log(">>", cmd[:40], "->", resp.replace("\r\n", " | ")[:100])
        if expect and expect not in resp:
            return None
        return resp

    def at_long(self, cmd, timeout_s=180, poll_s=0.2):
        """Command with a long response; reads continuously and ends on
        OK/ERROR. poll_s is the RESOLUTION when timing is measured around
        it (pitfall 77). Returns the whole response or None."""
        self._drain()
        t0 = time.ticks_ms()
        self._write_all(cmd + "\r")
        s = self._answer(timeout_s, max(1, int(poll_s * 1000)))
        if self._trace is not None:
            self._trace_add(cmd, t0, s)
        return s or None

    def _trace_add(self, cmd, t0, resp):
        """A3: "<cmd> <ms>ms <answer>" -- short, for diag.step6."""
        a = " ".join((resp or "-").split())
        self._trace.append("%s %dms %s" % (cmd[3:16],
                                           time.ticks_diff(time.ticks_ms(),
                                                           t0), a[:28]))

    def wait_urc(self, prefix, timeout_s=60, stop_on=("ERROR",), accept=None):
        """Wait for a line starting with `prefix`; returns it or None.
        stop_on ends the wait when the command failed and the URC will
        never come (a closed MQTT client used to cost 2 x 15 s). accept
        (line -> bool) skips matching lines that are not the answer yet.
        Only COMPLETE lines are matched and only the unfinished tail is
        kept (U4); the prompts '>' / CONNECT have no newline."""
        tail = ""
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < timeout_s * 1000:
            d = self._rx_all()
            if d:
                lines = (tail + d.decode("utf-8", "ignore")).split("\n")
                tail = lines.pop()[-URC_TAIL_B:]
                for line in lines:
                    line = line.strip()
                    if line.startswith(prefix) and (
                            accept is None or accept(line)):
                        return line
                    for tok in stop_on:
                        if tok in line:
                            return None
                if prefix in PROMPTS and tail.strip().startswith(prefix):
                    return tail.strip()
            self._pause()             # S1: 10 ms resolution (prompt_ms)
        return None

    def read_lines(self, line, timeout_s):
        """READ ONLY until line(x) returns True for a complete line, or
        timeout_s. Every line is seen (wait_urc() returns at its match and
        drops the rest of that read -- the dnsgip address and the ping
        lines come in one read, K21 B5). Returns True when line() ended
        it."""
        tail = ""
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < timeout_s * 1000:
            d = self._rx_all()
            if d:
                ls = (tail + d.decode("utf-8", "ignore")).split("\n")
                tail = ls.pop()[-URC_TAIL_B:]
                for x in ls:
                    x = x.strip()
                    if x and line(x):
                        return True
            self._pause()
        return False

    @staticmethod
    def payload(resp, prefix):
        for l in (resp or "").splitlines():
            l = l.strip()
            if l.startswith(prefix):
                return l[len(prefix):].strip()
        return None

    # ---------- network ----------
    def urc_cfg(self):
        """Enable URCs. NOT persistent across AT+CFUN=0/1 (pitfall 3b):
        call from init() and cfun_cycle()."""
        self.at("AT+QCSCON=1", expect=None)
        self.at('AT+QCFG="psm/urc",1', expect=None)
        self.at("AT+CEREG=4", wait=0.5, expect=None)

    def at_ready(self, tries=None):
        """Does the module answer AT? One query must not decide (pitfall 70)."""
        n = max(1, cfg.MODEM_AT_TRIES if tries is None else tries)
        for i in range(n):
            if self.at("AT", wait=0.5) is not None:
                return True
            if i + 1 < n:
                self._sleep(1)
        return False

    # ---------- PWRKEY / RESET_N (the same pin inside the module) ----------
    def _pulse(self, ms):
        """Drive PWRKEY low for `ms` with GC off; returns the MEASURED width
        in ms or None. A GC pause could stretch 550 ms past 650 ms and turn
        a wake-up into a power-down (pitfall 86). No tick() inside: the
        longest pulse (3.8 s) is far below the 8 s watchdog."""
        import gc
        self.expect_rdy()              # D11: this boot is ours
        try:
            # pull=None is mandatory (pitfall 73)
            p = Pin(cfg.PWRKEY_PIN, Pin.OPEN_DRAIN, value=1, pull=None)
            gc.collect()
            gc.disable()
            try:
                t0 = time.ticks_us()
                p.value(0)
                time.sleep_ms(ms)
                p.value(1)
                real = time.ticks_diff(time.ticks_us(), t0) / 1000.0
            finally:
                gc.enable()
        except Exception as e:
            self.log("  PWRKEY: pulse failed: %s" % e)
            return None
        # S7: the budget of its KIND (>= 2 s low = RESET_N, HW design 3.7)
        self._pl["reset" if ms >= RESET_OK_MS[0] else "pwrkey"].append(
            time.ticks_ms())
        self._pulses_persist()
        self.pulses = getattr(self, "pulses", 0) + 1
        return round(real, 1)

    def pwrkey_pulse(self, ms=None):
        """One PWRKEY pulse (power-on / wake). Returns True when sent;
        the measured width is in self.last_pulse_ms."""
        if not cfg.PWRKEY_ENABLED or cfg.PWRKEY_PIN is None:
            return False
        ms = min(int(ms or cfg.PWRKEY_PULSE_MS), int(cfg.PWRKEY_MAX_MS))
        self.log("  PWRKEY: pulse %d ms" % ms)
        self.last_pulse_ms = self._pulse(ms)
        return self.last_pulse_ms is not None

    def reset_pulse(self, ms=None):
        """RESET_N pulse -- the same pin as PWRKEY inside the module (HW
        design 3.7): 2000-3800 ms low resets it. Own cap, other intent than
        pwrkey_pulse(). Returns the measured width or None."""
        if not cfg.PWRKEY_ENABLED or cfg.PWRKEY_PIN is None:
            return None
        ms = min(int(ms or cfg.RESET_PULSE_MS), RESET_MAX_MS)
        self.log("  RESET_N: pulse %d ms" % ms)
        return self._pulse(ms)

    # ---------- S7 (R16): pulse budgets, separate per kind, across restart --
    def _pulse_ok(self, kind):
        """May a pulse of `kind` go now?
          pwrkey  550 ms: no gap (below 650 ms nothing switches off, HW
                  design 3.6.2.1), PWRKEY_MAX_PER_H only as loop detection;
          reset   RESET_N: RESET_MIN_GAP_S since the last RESET_N and
                  RESET_MAX_PER_H per sliding hour."""
        now = time.ticks_ms()
        lst = [t for t in self._pl[kind]
               if time.ticks_diff(now, t) < 3600 * 1000]
        self._pl[kind] = lst
        if kind == "pwrkey":
            return len(lst) < cfg.PWRKEY_MAX_PER_H
        if len(lst) >= cfg.RESET_MAX_PER_H:
            return False
        return not lst or time.ticks_diff(now, lst[-1]) \
            >= cfg.RESET_MIN_GAP_S * 1000

    def pulse_wait_s(self):
        """Seconds until SOME pulse is allowed again (0 = now)."""
        if self._pulse_ok("pwrkey") or self._pulse_ok("reset"):
            return 0
        now = time.ticks_ms()
        waits = []
        for kind, lim in (("pwrkey", cfg.PWRKEY_MAX_PER_H),
                          ("reset", cfg.RESET_MAX_PER_H)):
            lst = self._pl[kind]
            if len(lst) >= lim:
                waits.append(3600 - time.ticks_diff(now, lst[-lim]) // 1000)
            elif kind == "reset" and lst:
                waits.append(cfg.RESET_MIN_GAP_S
                             - time.ticks_diff(now, lst[-1]) // 1000)
        return max(1, min(waits)) if waits else 0

    def pulses_exhausted(self):
        return self.pulse_wait_s() > 0

    def pulses_load(self, saved, now_epoch=None):
        """Pulse times of the previous runs: {kind: [epoch]} (store). With
        an unknown age (RTC not set yet, a stamp from the future) a pulse
        counts as JUST before this start: a restart must not bypass the
        limit (R16). Only the last hour is ever saved."""
        if not isinstance(saved, dict):
            return
        now = time.ticks_ms()
        rtc_ok = now_epoch is not None and now_epoch >= EPOCH_VALID
        for kind in ("pwrkey", "reset"):
            for e in saved.get(kind) or []:
                try:
                    age = now_epoch - int(e) if rtc_ok else 0
                except (TypeError, ValueError):
                    continue
                age = max(0, age)
                if age < 3600:
                    self._pl[kind].append(time.ticks_add(now, -age * 1000))
            self._pl[kind].sort(key=lambda t: time.ticks_diff(t, now))

    def pulses_epochs(self, now_epoch):
        """{kind: [epoch]} of the last hour, for the caller to persist."""
        now = time.ticks_ms()
        return dict((k, [int(now_epoch - time.ticks_diff(now, t) // 1000)
                         for t in v if time.ticks_diff(now, t) < 3600 * 1000])
                    for k, v in self._pl.items())

    def _pulses_persist(self):
        if self.pulse_save is not None:
            try:
                self.pulse_save(self)
            except Exception:
                pass

    def _listen(self, seconds, token, until=True):
        """READ the UART only (no AT) for up to `seconds`. S5: ends right
        after `token` (until=True; 11.03b always waited all of it) and
        returns (seen, URC lines) -- +CEREG, +QPSMTIMER, PSM POWER DOWN,
        +QCSCON, RDY."""
        buf = ""
        urcs = []
        t0 = time.ticks_ms()
        seen = False
        while time.ticks_diff(time.ticks_ms(), t0) < int(seconds * 1000):
            d = self._rx_all()
            if d:
                lines = (buf + d.decode("utf-8", "ignore")).split("\n")
                buf = lines.pop()[-URC_TAIL_B:]
                for ln in lines:
                    ln = ln.strip()
                    if ln and (ln[0] == "+" or "POWER DOWN" in ln
                               or ln == "RDY"):
                        urcs.append(ln[:80])
                        del urcs[:-16]
                    if token in ln:
                        seen = True
                if token in buf:
                    seen = True
                if seen and until:
                    break
            self._pause()
        return seen, urcs

    def _await_at(self, t0, limit_s):
        """S5: AT right away and repeatedly until it answers or limit_s
        after t0 (the pulse / the reboot command). True = answered."""
        while True:
            if self.at("AT", wait=0.5) is not None:
                return True
            if time.ticks_diff(time.ticks_ms(), t0) >= limit_s * 1000:
                return False
            self._sleep(0.5)

    def _current_before(self, sample, seconds=5):
        """Mean and max current over `seconds` before a pulse. Quiet = no
        radio peak (pitfall 95: silence decides, not the level)."""
        if sample is None:
            return {}
        vals = []
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < int(seconds * 1000):
            try:
                vals.append(sample() * 1000.0)
            except Exception:
                pass
            self._sleep(0.1)
        if not vals:
            return {}
        avg = sum(vals) / len(vals)
        mx = max(vals)
        return {"i_before_ma": round(avg, 2), "i_max_before_ma": round(mx, 2),
                "quiet_before": mx < avg + 15}

    def _cops_kind_wait(self, seconds=15):
        """COPS? repeatedly until it says psm_wake or reboot (pitfall 92)."""
        kind = "unknown"
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < int(seconds * 1000):
            kind = cops_kind(self.at_long("AT+COPS?", 5))
            if kind != "unknown":
                break
            self._sleep(2)
        return kind

    def revive(self, why, sample=None):
        """Bring a DEAF module back, where the deafness was detected.

        Ladder: 0 at_ready(2) | 1 re-create the UART | 2 current, pulse
        550 ms, listen for RDY, at_ready(5) | 3 RESET_N 2.5 s, listen,
        at_ready(5) | -1 nothing helped. S7: each pulse kind has its own
        budget; level 2 not allowed -> straight to level 3 when RESET_N
        is. After an answer at level 2/3, BEFORE init(): COPS? (cops_kind)
        and CPSMS? (still armed?). S8: was = "psm" when PSM POWER DOWN is
        newer than the last answer of the module, or the current was quiet
        and >= PSM_DROP_MA below the reference; else "deaf" (cops_kind says
        "reboot" after a PSM wake on BG95M3LAR02A04, 29. 9.).
        Never touches flash; callers report and persist.
        Returns a dict, also kept in self.last_revive and self.revive_log."""
        util.BB_FORCE[0] += 1          # revive lines go to the black box
        util.crumb("revive")
        try:
            return self._revive(why, sample or self.sample)
        finally:
            util.BB_FORCE[0] -= 1

    def _was(self, out):
        """S8: PSM or a deaf module? Evidence independent of cops_kind.
        The ORDER of the lines decides (one read can carry both)."""
        d, a = self.psm_down_n, self.answer_n
        if d is not None and (a is None or d > a):
            return "psm", "urc"
        ref = self._i_point_ma if self._i_point_ma is not None \
            else self.i_ref_ma
        ib = out.get("i_before_ma")
        if out.get("quiet_before") and ref is not None and ib is not None \
                and ref - ib >= PSM_DROP_MA:
            return "psm", "current"
        return "deaf", None

    def _revive(self, why, sample):
        t0 = time.ticks_ms()
        out = {"why": why, "ok": False, "level": -1, "saw_rdy": False}
        self.log("REVIVE (%s): level 0 -- Esc, AT" % why)
        # a module stuck in '>' swallows AT and ignores 550 ms (Z2, U3)
        out["esc_ok"] = self._esc()
        if self.at_ready(tries=2):
            out["ok"], out["level"] = True, 0
            return self._revive_done(out, t0)
        self.log("REVIVE: level 1 -- UART re-init, Esc, AT")
        try:
            self.uart.deinit()
        except Exception:
            pass
        self._uart_open()
        out["esc_ok"] = self._esc() or out["esc_ok"]
        if self.at_ready(tries=2):
            out["ok"], out["level"] = True, 1
            return self._revive_done(out, t0)
        if not (cfg.REVIVE_ENABLED and cfg.PWRKEY_ENABLED
                and cfg.PWRKEY_PIN is not None):
            out["stop"] = "no_pwrkey"
            return self._revive_done(out, t0)
        can_2, can_3 = self._pulse_ok("pwrkey"), self._pulse_ok("reset")
        if not (can_2 or can_3):
            out["stop"] = "rate_limited"
            self.rate_limited = True
            self.log("REVIVE: pulse budget exhausted -- no pulse (S7)")
            return self._revive_done(out, t0)
        # S6: inside a PSM point the quiet window is 20 s
        out.update(self._current_before(
            sample, PSM_QUIET_S if self._i_point_ma is not None else 5))
        out["was"], by = self._was(out)
        if by:
            out["was_by"] = by
        t_p = time.ticks_ms()
        if can_2:
            self.log("REVIVE: level 2 -- PWRKEY %d ms" % cfg.PWRKEY_PULSE_MS)
            w = self._pulse(min(int(cfg.PWRKEY_PULSE_MS),
                                int(cfg.PWRKEY_MAX_MS)))
            out["pulse_ms"] = w
            out["pulse_valid"] = w is not None and \
                PULSE_OK_MS[0] <= w <= PULSE_OK_MS[1]
            t_p = time.ticks_ms()
            out["saw_rdy"] = self._listen(10, "RDY")[0]
            if self._await_at(t_p, WAKE_ANSWER_S):
                out["ok"], out["level"] = True, 2
        else:
            self.log("REVIVE: level 2 not allowed (S7 budget) -> level 3")
        if not out["ok"]:
            if not self._pulse_ok("reset"):
                out["stop"] = "rate_limited"
                self.rate_limited = True
                return self._revive_done(out, t0)
            self.log("REVIVE: level 3 -- RESET_N %d ms" % cfg.RESET_PULSE_MS)
            w = self.reset_pulse()
            out["reset_ms"] = w
            out["reset_valid"] = w is not None and \
                RESET_OK_MS[0] <= w <= RESET_OK_MS[1]
            t_p = time.ticks_ms()
            out["saw_rdy"] = self._listen(15, "RDY")[0]
            if self._await_at(t_p, RESET_ANSWER_S):
                out["ok"], out["level"] = True, 3
        if out["ok"]:
            out["t_answer_s"] = round(
                time.ticks_diff(time.ticks_ms(), t_p) / 1000.0, 1)
            # evidence BEFORE init() rewrites the state
            out["cops_kind"] = self._cops_kind_wait(15)
            out["cpsms_mode_after"] = self.psm_mode()
            self.init(pulse=False)
        return self._revive_done(out, t0)

    def _revive_done(self, out, t0):
        out["t_revive_s"] = round(time.ticks_diff(time.ticks_ms(), t0) / 1000.0, 1)
        self.last_revive = out
        # reported: every real revive, and a level 0 that needed Esc (the
        # proof of a module hung in '>', U3)
        if out["level"] != 0 or out.get("esc_ok"):
            self.revive_log.append(out)
            del self.revive_log[:-8]      # bounded
        self.log("REVIVE (%s): ok=%s level=%s rdy=%s cops=%s esc=%s was=%s"
                 % (out["why"], out["ok"], out["level"], out.get("saw_rdy"),
                    out.get("cops_kind"), out.get("esc_ok"), out.get("was")))
        return out

    def init(self, pulse=True):
        """AT layer basics. Returns True when the module answers.
        ESCALATES instead of restarting: Esc, AT, then a pulse, then AT
        again. self.esc_ok = the Esc was answered (the module hung in '>')."""
        self.esc_ok = self._esc()
        # F3: after a (re)start nothing is known about the radio or eDRX
        self.radio_is_on = None
        self._edrx_off_ok = False
        if self.esc_ok:
            self.log("  module was stuck in '>' input -- Esc freed it (Z2)")
        if not self.at_ready():
            if not (pulse and self.pwrkey_pulse()):
                return False
            self._sleep(3)
            if not self.at_ready():
                return False
            # proof is the AT ANSWER, not the pulse; main.py writes flash
            self.pwrkey_woke = True
            self.log("  module answered only after a PWRKEY pulse")
        self.at("ATE0", wait=0.3, expect=None)
        self.at('AT+QCFG="nwscanmode",3,1', expect=None)   # LTE only
        self.at('AT+QURCCFG="urcport","uart1"', expect=None)   # persistent
        # <format> resets to 0 after a module restart; numeric PLMN is
        # needed to cross-check the label against QNWINFO (pitfall 76)
        self.at("AT+COPS=3,2", expect=None)
        self.urc_cfg()
        return True

    def boot_up(self, first=True):
        """Start ladder (R11): Esc -> AT -> 550 ms PWRKEY -> AT (init()),
        then RESET_N 2.5 s -> RDY -> AT. A hung but running module ignores
        550 ms (HW design 3.6: power-down needs 650-1500 ms); RESET_N 2-3.8 s
        resets it (3.7) -- on 26. 9. 35 silent starts never tried it.
        S7: the pulses follow the budget unless first = the first start
        after power-on (PWRON_RESET). Returns {"ok", "esc_ok", "reset_n"[,
        "reset_ms", "rdy", "stop"]}; stop = "rate_limited" when a pulse
        was needed and refused."""
        util.crumb("boot_up")
        can_2 = first or self._pulse_ok("pwrkey")
        out = {"ok": self.init(pulse=can_2), "reset_n": False,
               "esc_ok": bool(getattr(self, "esc_ok", False))}
        if out["ok"] or not (cfg.PWRKEY_ENABLED
                             and cfg.PWRKEY_PIN is not None):
            return out
        if not (first or self._pulse_ok("reset")):
            out["stop"] = "rate_limited"
            self.rate_limited = True
            self.log("Start: module silent, pulse budget exhausted (S7)")
            return out
        self.log("Start: no AT answer even after PWRKEY -> RESET_N %d ms"
                 % cfg.RESET_PULSE_MS)
        out["reset_n"] = True
        out["reset_ms"] = self.reset_pulse()
        t_r = time.ticks_ms()
        out["rdy"] = self._listen(15, "RDY")[0]
        self._await_at(t_r, RESET_ANSWER_S)
        out["ok"] = self.init(pulse=False)
        if out["ok"]:
            self.log("Start: module answers after RESET_N (RDY=%s)"
                     % out["rdy"])
        return out

    def module_reboot(self, timeout_s=120):
        """Reboot the MODULE (R12), not only the Pico: AT+CFUN=1,1 = reset
        the UE, then full functionality (AT manual 2.22); no RDY and no AT
        -> RESET_N 2.5 s (HW design 3.7). Then init() and registration.
        NVM (PSM, eDRX, COPS, iotopmode) survives both. S5: goes on right
        after RDY. Returns {"ok", "how", "rdy"[, "reg_s"]}."""
        util.crumb("module_reboot")
        self.log("MODULE REBOOT: AT+CFUN=1,1 (reset UE, full functionality)")
        self.expect_rdy()              # D11
        self._drain()
        self._write_all("AT+CFUN=1,1\r")
        t_c = time.ticks_ms()
        out = {"how": "cfun11", "rdy": self._listen(20, "RDY")[0]}
        if not self._await_at(t_c, RESET_ANSWER_S if out["rdy"] else 22):
            self.log("MODULE REBOOT: no RDY, no AT -> RESET_N %d ms"
                     % cfg.RESET_PULSE_MS)
            out["how"] = "reset_n"
            self.reset_pulse()
            t_r = time.ticks_ms()
            out["rdy"] = self._listen(15, "RDY")[0]
            self._await_at(t_r, RESET_ANSWER_S)
        out["ok"] = self.init(pulse=False)
        if out["ok"]:
            out["reg_s"] = self.wait_reg(timeout_s)
        self.log("MODULE REBOOT: ok=%s how=%s rdy=%s reg=%s"
                 % (out["ok"], out["how"], out["rdy"], out.get("reg_s")))
        return out

    def psm_cfg_ensure(self):
        """<PSM_version> with Rel-12 PSM (bit 2) -- written ONLY when the
        stored value differs (NVM; it takes effect after reboot, PSM AN
        3.2.3). Called once at start, not in every CFUN cycle."""
        thr, ver = self.psm_cfg_read()
        if ver is not None and (ver & PSM_VERSION_REL12) \
                and thr == PSM_CFG_THRESHOLD_S:
            return ver
        self.at("AT+QPSMCFG=%d,%d" % (PSM_CFG_THRESHOLD_S, PSM_VERSION_REL12),
                expect=None)
        self.log("  QPSMCFG %s,%s -> %d,%d" % (thr, ver, PSM_CFG_THRESHOLD_S,
                                              PSM_VERSION_REL12))
        return PSM_VERSION_REL12

    def psm_cfg_read(self):
        """(threshold, PSM_version) from AT+QPSMCFG?, else (None, None)."""
        v = self.payload(self.at_long("AT+QPSMCFG?", 5), "+QPSMCFG:")
        if not v:
            return None, None
        p = [x.strip().strip('"') for x in v.split(",")]
        try:
            return int(p[0]), int(p[1])
        except (ValueError, IndexError):
            return None, None

    def is_registered(self):
        """Reads until the actual answer (no fixed sleep). 11.05c: through
        reg_state() -- also when CEREG n=4 is blind."""
        return self.reg_state().get("stat") in ("1", "5")

    def reg_state(self):
        """Registration that does NOT depend on CEREG n=4 (11.05c A1,
        pitfall 149). (1) AT+CEREG? as before; (2) no +CEREG: line in an
        answer (OK / ERROR / +CME ERROR only -- VF Cat-M with a legacy
        T3412) -> AT+CGATT? (AT manual 9.1: 1 = PS attached) and the PLMN
        from AT+COPS? (numeric, init) / QNWINFO. Returns {"stat", "how":
        "cereg" | "cgatt" | None[, "plmn", "blind", "resp"]}. A module that
        does not answer at all is silent, not blind."""
        r = self.at_long("AT+CEREG?", 5)
        f = cereg_fields(r)
        if f is None and r and self._booting(r):
            # D12 (24. 10. 16:16:21): the answer was the module's start
            # (RDY ... APP RDY), not a blind CEREG -- wait for its end, ask
            # again, never set cereg_blind from it
            self.log("  module boot in progress (CEREG? saw RDY) -- waiting "
                     "for APP RDY")
            if "APP RDY" not in r:
                self._listen(BOOT_WAIT_S, "APP RDY")
            self._drain()
            r = self.at_long("AT+CEREG?", 5)
            f = cereg_fields(r)
            if f is None and (not r or self._booting(r)):
                return {"stat": None, "how": None}
        if f is not None:
            return {"stat": f.get("stat"), "how": "cereg", "resp": r}
        if r is None:
            return {"stat": None, "how": None}
        self.cereg_blind = True
        self._cereg_blind_diag(r)
        g = self.payload(self.at("AT+CGATT?", wait=0.8, expect=None),
                         "+CGATT:")
        if g is not None and g.strip() == "1":
            return {"stat": "1", "how": "cgatt", "blind": True,
                    "plmn": self.cops_plmn() or self.camped_plmn()}
        return {"stat": None, "how": None, "blind": True}

    @staticmethod
    def _booting(r):
        """D12: an answer that is the module's start-up URCs."""
        for t in BOOT_TOKENS:
            if t in r:
                return True
        return False

    def _cereg_blind_diag(self, r):
        """Once per point: the RAW answer of AT+CEREG? and the same with
        n=2 (AT+CEREG=2 -> ? -> =4) -- ERROR, empty or another format?"""
        if self._blind_diag_done:
            return
        self._blind_diag_done = True
        raw = repr((r or "").strip())[:120]
        self.log("  !! CEREG? raw %s -- no +CEREG line (n=4 blind, legacy "
                 "T3412?)" % raw)
        self.at("AT+CEREG=2", expect=None)
        r2 = self.at_long("AT+CEREG?", 5)
        self.at("AT+CEREG=4", wait=0.5, expect=None)
        raw2 = repr((r2 or "").strip())[:120]
        self.log("  CEREG=2: CEREG? raw %s; CEREG=4 again" % raw2)
        self._cereg_raw = ("n4=%s n2=%s" % (raw[:50], raw2[:50]))[:110]

    def _reg_flags(self, out):
        """11.05c A1: how the registration of a point was seen and whether
        the network's TAU fits T3412-ext (fields for the data)."""
        if out.get("how"):
            out["reg_how"] = out["how"]
        if self.cereg_blind:
            out["cereg_blind"] = True
            if self._cereg_raw:
                out["cereg_raw"] = self._cereg_raw
        t = out.get("granted_tau_s")
        if t and not t3412_ext_ok(t):
            out["tau_legacy"] = True

    def registration_time_s(self):
        """Time since AT+CFUN=1, or None. The stamp is CONSUMED."""
        t0 = getattr(self, "_radio_on_at", None)
        if t0 is None:
            return None
        self._radio_on_at = None
        dt = time.ticks_diff(time.ticks_ms(), t0) / 1000.0
        return round(dt, 2) if 0 <= dt < 3600 else None

    def wait_reg(self, timeout_s=180, log_every_s=0):
        """Wait for registration by polling. Returns seconds or None."""
        t0 = time.ticks_ms()
        nxt = log_every_s
        while time.ticks_diff(time.ticks_ms(), t0) < timeout_s * 1000:
            if self.is_registered():
                return time.ticks_diff(time.ticks_ms(), t0) / 1000
            el = time.ticks_diff(time.ticks_ms(), t0) / 1000
            if log_every_s and el >= nxt:
                nxt = el + log_every_s
                self.log("    reg %3.0f s: %s" % (el, self.net_state()))
            self._sleep(0.5)
        return None

    def _reg_since_on(self):
        """S5: a +CEREG with <stat> 1/5 seen by ANY read after AT+CFUN=1
        (a URC that fell into a flush of cfun_cycle() is not lost).
        Returns (ticks_ms, granted dict) or None."""
        t_on = getattr(self, "_radio_on_at", None)
        at = self.reg_seen_at
        if at is None or t_on is None or time.ticks_diff(at, t_on) < 0:
            return None
        g = {}
        c = self.last_cereg_urc
        if c is not None and time.ticks_diff(c[2], t_on) >= 0:
            g = {"granted_act_s": c[0], "granted_tau_s": c[1]}
        return at, g

    def wait_reg_urc(self, timeout_s, log_every_s=30, query_every_s=10):
        """Detect registration from the +CEREG URC; query only as fallback.

        Returns {"t", "how", "granted"[, "t_register_s"]}:
          how           "urc" | "cereg" | "camped" | "timeout"
          granted       PSM timers of the +CEREG that said "registered" --
                        URC or n=4 query (S5: 11.03b took them only from a
                        URC caught here and asked again after the wait)
          t_register_s  time since AT+CFUN=1, ONLY for how == "urc"
        Steps: a URC already seen since AT+CFUN=1, one query at start, then
        LISTEN; a fallback query every query_every_s; QNWINFO "camped" only
        in the last third. URCs need AT+CEREG=4, restored by cfun_cycle()
        BEFORE this wait. A +QPSMTIMER on the way is in self.last_psm_timer."""
        t0 = time.ticks_ms()
        buf = ""
        nxt_log = log_every_s
        nxt_q = 0.0                     # first query right away
        camped = 0
        min_camped_s = max(15, timeout_s * 0.6)
        out = {"t": None, "how": "timeout", "granted": {}}

        def by_urc(t_seen, g):
            el = time.ticks_diff(time.ticks_ms(), t0) / 1000.0
            out["t"], out["how"], out["granted"] = el, "urc", g
            t_on = getattr(self, "_radio_on_at", None)
            self._radio_on_at = None
            if t_on is not None:
                dt = time.ticks_diff(t_seen, t_on) / 1000.0
                if 0 <= dt < 3600:
                    out["t_register_s"] = round(dt, 2)
            return out

        while True:
            el = time.ticks_diff(time.ticks_ms(), t0) / 1000.0
            if el >= timeout_s:
                self._radio_on_at = None      # consume the stamp anyway
                return out
            d = self._rx_all()
            if d:
                buf += d.decode("utf-8", "ignore")
                parts = buf.split("\n")
                buf = parts[-1][-URC_TAIL_B:]
                for line in parts[:-1]:
                    line = line.strip()
                    if not line.startswith("+CEREG:"):
                        continue
                    f = cereg_fields(line)
                    if not f or f.get("stat") not in ("1", "5"):
                        continue
                    return by_urc(time.ticks_ms(), cereg_timers(line))
            seen = self._reg_since_on()
            if seen is not None:
                return by_urc(seen[0], seen[1])
            if el >= nxt_q:
                nxt_q = el + query_every_s
                st = self.reg_state()
                r = st.get("resp")
                seen = self._reg_since_on()
                if seen is not None and st.get("stat") not in ("1", "5"):
                    return by_urc(seen[0], seen[1])
                if st.get("how") == "cgatt":
                    # 11.05c A1: CEREG n=4 blind (legacy T3412), PS attach
                    # says registered -- BEFORE the "camped" path
                    out["t"], out["how"] = el, "cgatt"
                    t_on = getattr(self, "_radio_on_at", None)
                    self._radio_on_at = None
                    if t_on is not None:
                        dt = time.ticks_diff(time.ticks_ms(), t_on) / 1000.0
                        if 0 <= dt < 3600:
                            out["t_register_s"] = round(dt, 2)
                    return out
                if st.get("blind"):
                    nxt_q = el + BLIND_POLL_S
                if cereg_stat(r) in ("1", "5"):
                    # a query only says "already registered": no timing
                    out["t"], out["how"] = el, "cereg"
                    for ln in (r or "").splitlines():
                        g = cereg_timers(ln)
                        if g:
                            out["granted"] = g      # n=4 query carries them
                    self._radio_on_at = None
                    return out
                if el >= min_camped_s:
                    if self.current_rat():
                        camped += 1
                        if camped >= 2:
                            self.log("    reg %3.0f s: CEREG silent, QNWINFO "
                                     "sees a network -- last try" % el)
                            out["t"], out["how"] = el, "camped"
                            self._radio_on_at = None
                            return out
                    else:
                        camped = 0
            if log_every_s and el >= nxt_log:
                nxt_log = el + log_every_s
                self.log("    reg %3.0f s: %s" % (el, self.net_state()))
            self._pause(100)

    def net_state(self):
        """Short network state for the log (11.05c: + CGATT)."""
        parts = []
        for cmd, pref in (("AT+CEREG?", "+CEREG:"), ("AT+CGATT?", "+CGATT:"),
                          ("AT+QNWINFO", "+QNWINFO:"),
                          ("AT+QIACT?", "+QIACT:")):
            v = self.payload(self.at(cmd, wait=0.8, expect=None), pref)
            parts.append("%s=%s" % (pref.strip(":+"), v if v else "-"))
        return " ".join(parts)

    def pdp_active(self, cid=1):
        """Is PDP context `cid` active? (+QIACT: <cid>,<state>,...)"""
        r = self.at("AT+QIACT?", wait=0.8, expect=None)
        for line in (r or "").splitlines():
            line = line.strip()
            if not line.startswith("+QIACT:"):
                continue
            p = [x.strip().strip('"') for x in line[7:].split(",")]
            if len(p) >= 2 and p[0] == str(cid) and p[1] == "1":
                return True
        return False

    def deactivate_pdp(self, cid=1, timeout_s=40):
        """AT+QIDEACT -- drop the context (needed after a network change)."""
        r = self.at_long("AT+QIDEACT=%d" % cid, timeout_s)
        return bool(r) and "OK" in r and "ERROR" not in r

    def activate_pdp(self, timeout_s=60, retries=2, cid=1, force=False):
        """Activate the PDP context. Returns ok (bool).

        Ask AT+QIACT? first: registration usually creates the context and
        AT+QIACT=1 then returns ERROR (pitfall 31). No timing is returned:
        activation is faster than the measuring apparatus (pitfall 77)."""
        if force:
            self.log("  PDP: forced re-activation (network change)")
            self.deactivate_pdp(cid)
        ok = False if force else self.pdp_active(cid)
        t0 = time.ticks_ms()             # for the log only
        if ok:
            self.at('AT+QIDNSCFG=1,"8.8.8.8","8.8.4.4"', expect=None)
            return True
        for attempt in range(retries + 1):
            if ok:
                break
            r = self.at_long("AT+QIACT=%d" % cid, timeout_s, poll_s=0.05)
            ok = bool(r) and "OK" in r and "ERROR" not in r
            if ok:
                break
            # ERROR may still mean "already active" (race with attach)
            if self.pdp_active(cid):
                ok = True
                break
            self.log("  QIACT failed (%d/%d): %s"
                     % (attempt + 1, retries + 1,
                        (r or "<no answer>").strip()[:40]))
            if attempt < retries:
                self._sleep(3)
        t = time.ticks_diff(time.ticks_ms(), t0) / 1000
        if not ok:
            self.log("  QIACT failed after %.1f s -- %s" % (t, self.net_state()))
        self.at('AT+QIDNSCFG=1,"8.8.8.8","8.8.4.4"', expect=None)
        return ok

    def data_counter(self):
        """AT+QGDCNT? -> (sent_B, received_B) or (None, None). Callers use
        the DIFFERENCE around a radio operation."""
        v = self.payload(self.at("AT+QGDCNT?", wait=0.8, expect=None),
                         "+QGDCNT:")
        if not v:
            return None, None
        p = [x.strip() for x in v.split(",")]
        try:
            return int(p[0]), int(p[1])
        except (ValueError, IndexError):
            return None, None

    def sync_rtc(self):
        """NITZ time -> Pico RTC, stored as UTC. AT+QLTS=2 returns LOCAL
        time with an offset in QUARTER HOURS ('+08' = +2 h, pitfall 20)."""
        v = self.payload(self.at("AT+QLTS=2", wait=1.0, expect=None), "+QLTS:")
        try:
            p = v.strip().strip('"').split(",")
            y, mo, dd = [int(x) for x in p[0].split("/")]
            hh, mm, ss = [int(x) for x in p[1][:8].split(":")]
            tz = p[1][8:]                       # '+08' / '-04' / ''
            off_s = int(tz) * 15 * 60 if tz else 0
            t = time.mktime((y, mo, dd, hh, mm, ss, 0, 0)) - off_s
            y, mo, dd, hh, mm, ss, wd, _ = time.localtime(t)
            if y < 2025:                        # no network time
                return False
            RTC().datetime((y, mo, dd, wd, hh, mm, ss, 0))
            return True
        except Exception:
            return False

    def net_info(self):
        d = {}
        # query vs URC field shift -- see cereg_fields()
        c = cereg_fields(self.at("AT+CEREG?", wait=0.8))
        if c:
            try:
                d["reg"] = int(c["stat"])
            except (ValueError, KeyError):
                pass
            if c.get("tac") and c.get("cellid"):
                d["tac"], d["cellid"] = c["tac"], c["cellid"]
        # LABEL ONLY WITH A CONFIRMED REGISTRATION (pitfall 76): QNWINFO
        # reports the CAMPED cell; `oper` is filled only when CEREG says
        # 1/5 and numeric COPS? matches QNWINFO. Otherwise camped_*.
        reg_ok = d.get("reg") in (1, 5)
        d["registered"] = bool(reg_ok)
        v = self.payload(self.at("AT+QNWINFO", wait=1.0, expect=None), "+QNWINFO:")
        if v:
            p = [x.strip().strip('"') for x in v.split(",")]
            if len(p) >= 4:
                d["tech"], d["band"] = p[0], p[2]
                r = rat_from_tech(p[0])
                if r:
                    d["rat"] = r
                try:
                    d["earfcn"] = int(p[3])
                except ValueError:
                    pass
                camp = p[1]
                cops = self.cops_plmn() if reg_ok else None
                if reg_ok and camp and (cops is None or cops == camp):
                    d["oper"] = camp
                elif camp:
                    d["camped_plmn"] = camp
                    if d.get("earfcn") is not None:
                        d["camped_earfcn"] = d["earfcn"]
                    if cops:
                        d["cops_plmn"] = cops
        # Signal only when QNWINFO knows the cell: right after cfun_cycle()
        # QCSQ returns the -44 dBm saturation code (pitfall 14).
        if d.get("tech"):
            d.update(self.qcsq_read())
        v = self.payload(self.at('AT+QCFG="celevel"', wait=0.8, expect=None),
                         '+QCFG: "celevel",')
        if v is not None:
            try:
                d["celevel"] = int(v)
            except ValueError:
                pass
        return d

    def qcsq_read(self, tries=1):
        """AT+QCSQ -> {"rsrp", "rssi", "sinr_raw"[, "rsrq"]} with VALID
        values only ({} otherwise). D17: tries > 1 asks again 1 s apart
        until the RSRP is valid (P on Cat-M read -44 dBm 3.3-3.8 s after
        its registration, 3/3 on 23001/catm 27.-29. 10.)."""
        d = {}
        for i in range(max(1, tries)):
            if i:
                self._sleep(QCSQ_TRIES_S)
            v = self.payload(self.at("AT+QCSQ", wait=0.8, expect=None),
                             "+QCSQ:")
            p = [x.strip().strip('"') for x in (v or "").split(",")]
            if len(p) >= 5 and p[0] != "NOSERVICE":
                try:
                    rssi, rsrp = int(p[1]), int(p[2])
                    sinr, rsrq = int(p[3]), int(p[4])
                except ValueError:
                    continue
                if valid_rsrq(rsrq):
                    d["rsrq"] = rsrq
                if valid_rsrp(rsrp):
                    d.update({"rsrp": rsrp, "rssi": rssi, "sinr_raw": sinr})
                    return d
        return d

    # ---------- RAT (Cat-M / NB-IoT) ----------
    def get_rat_cfg(self):
        """Configured RAT from AT+QCFG="iotopmode" (works without coverage)."""
        v = self.payload(self.at('AT+QCFG="iotopmode"', wait=0.8, expect=None),
                         '+QCFG: "iotopmode",')
        if v is None:
            return None
        try:
            return MODE_RAT.get(int(v.split(",")[0].strip()))
        except ValueError:
            return None

    def current_rat(self):
        """RAT in use according to AT+QNWINFO ('eMTC' / 'NBIoT')."""
        v = self.payload(self.at("AT+QNWINFO", wait=1.0, expect=None), "+QNWINFO:")
        return rat_from_tech(v.split(",")[0] if v else None)

    def wait_net_ready(self, timeout_s=15, step_s=2):
        """Wait until QNWINFO reports a technology after cfun_cycle()
        (otherwise cycle A would measure a saturated RSRP)."""
        t0 = time.ticks_ms()
        while True:
            r = self.current_rat()
            if r:
                return r
            if time.ticks_diff(time.ticks_ms(), t0) >= timeout_s * 1000:
                return None
            self._sleep(step_s)

    def cops_mode(self):
        """Operator selection mode from AT+COPS? (0 auto, 1 manual) or None."""
        v = self.payload(self.at("AT+COPS?", wait=1.0, expect=None), "+COPS:")
        if not v:
            return None
        try:
            return int(v.split(",")[0].strip())
        except ValueError:
            return None

    def cops_read(self):
        """(mode, plmn, act) from ONE AT+COPS? (cops_fields)."""
        return cops_fields(self.at("AT+COPS?", wait=1.0, expect=None))

    def lock_to(self, plmn, rat, timeout_s=120):
        """S4: manual lock AT+COPS=1,2,"<plmn>",<AcT> (a lock carries the
        RAT, pitfall 64), VERIFIED by reading AT+COPS?. Returns
          "ok"      already locked (network plmn, or not registered yet)
          "locked"  locked now
          "drift"   the module reports ANOTHER network
          "failed"  not locked, but no other network reported either."""
        util.crumb("lock")
        mode, cur, _a = self.cops_read()
        if mode == 1 and cur in (plmn, None):
            return "ok"
        act = RAT_ACT.get(rat)
        cmd = 'AT+COPS=1,2,"%s"' % plmn + ((",%d" % act) if act else "")
        self.log("  lock: COPS mode %s on %s -> %s" % (mode, cur, cmd))
        r = self.at_long(cmd, timeout_s)
        if (r is None or "ERROR" in r) and self.cfun_state() == 0:
            self._cfun(1)                  # the lock needs the radio on
            r = self.at_long(cmd, timeout_s)
        mode, cur, _a = self.cops_read()
        if cur and cur != plmn:
            self.log("  !! lock: the module reports %s, not %s" % (cur, plmn))
            return "drift"
        if mode == 1:
            return "locked"
        self.log("  !! lock on %s not applied (COPS mode %s)" % (plmn, mode))
        return "failed"

    def ensure_lock(self):
        """S4, before every mode C point and in probe_restore: is the series
        target (lock_target) locked? "none" = no target set."""
        if not self.lock_target:
            return "none"
        return self.lock_to(self.lock_target[0], self.lock_target[1])

    def select_operator(self, plmn=None, act=None, timeout_s=180):
        """plmn None -> AT+COPS=0, else AT+COPS=1,2,"<plmn>"[,<act>].
        Returns the time to registration in s or None."""
        t0 = time.ticks_ms()
        if plmn is None:
            cmd = "AT+COPS=0"
        elif act is None:
            cmd = 'AT+COPS=1,2,"%s"' % plmn
        else:
            cmd = 'AT+COPS=1,2,"%s",%d' % (plmn, act)
        r = self.at_long(cmd, timeout_s)
        if r is None or "ERROR" in r:
            self.log("  select_operator: %s -> %s" % (cmd, (r or "").strip()[:60]))
            return None
        if self.wait_reg(timeout_s) is None:
            return None
        return round(time.ticks_diff(time.ticks_ms(), t0) / 1000, 1)

    # ---------- TLS + MQTT ----------
    def tls_setup(self, ca_ufs):
        """SSL context 2. Sets EVERYTHING the measurement depends on --
        what is not set is inherited (pitfall 81). checkhost=1 checks the
        server name; session=0 because resumption does not work with
        Azure (measured, pitfall 81)."""
        self._ca = ca_ufs          # remembered for restore after CFUN
        for cmd in ('AT+QSSLCFG="cacert",2,"%s"' % ca_ufs,
                    'AT+QSSLCFG="seclevel",2,1',
                    'AT+QSSLCFG="sslversion",2,4',
                    'AT+QSSLCFG="ciphersuite",2,0xFFFF',
                    'AT+QSSLCFG="ignorelocaltime",2,0',
                    'AT+QSSLCFG="sni",2,1',
                    'AT+QSSLCFG="checkhost",2,1',
                    'AT+QSSLCFG="session",2,0'):
            self.at(cmd, expect=None)
        # D8 (24. 10. by hand): a CLEAN session -- a subscription never
        # outlives its connection, C2D wait in the hub's queue until TTL --
        # and +QMTRECV with the payload length (MQTT AN 3.2.1); not
        # persistent, set before every QMTOPEN (here and after CFUN/revive)
        for cmd in ('AT+QMTCFG="version",0,4', 'AT+QMTCFG="pdpcid",0,1',
                    'AT+QMTCFG="ssl",0,1,2', 'AT+QMTCFG="keepalive",0,40',
                    'AT+QMTCFG="session",0,1', 'AT+QMTCFG="recv/mode",0,0,1'):
            self.at(cmd, expect=None)

    def upload_ca(self, local_path, ufs_name):
        data = open(local_path, "rb").read()
        r = self.at('AT+QFLST="%s"' % ufs_name, expect=None) or ""
        # 11.05d D14: only the +QFLST: line -- with the echo on (a module
        # after a restart) the answer carries the command with the name
        for ln in r.splitlines():
            ln = ln.strip()
            if ln.startswith("+QFLST:") and ufs_name in ln and \
                    (",%d" % len(data)) in ln.replace(" ", ""):
                return True
        self.at('AT+QFDEL="%s"' % ufs_name, expect=None)
        self._drain()
        self._write_all('AT+QFUPL="%s",%d,100\r' % (ufs_name, len(data)))
        if self.wait_urc("CONNECT", 10) is None:
            return False
        if self._write_all(data) != len(data):    # big writes truncate (Z1)
            return False
        return self.wait_urc("+QFUPL:", 30) is not None

    def mqtt_close(self):
        """Close the MQTT client. Returns ticks_ms of the QMTCLOSE answer.
        With nothing open both commands ERROR at once (stop_on); the 2 s
        run-out only when something was really closed."""
        util.crumb("mqtt_close")
        self._drain()
        self._write_all("AT+QMTDISC=0\r")
        disc = self.wait_urc("+QMTDISC:", 15)
        self._drain()
        self._write_all("AT+QMTCLOSE=0\r")
        clos = self.wait_urc("+QMTCLOSE:", 15)
        t_close = time.ticks_ms()
        if disc is not None or clos is not None:
            self._sleep(2)
        return t_close

    def psm_recover(self):
        """The module stopped answering URCs -- CFUN cycle wakes it and
        applies a pending CPSMS=0. Returns True on success."""
        self.log("  module silent -> CFUN cycle (wake from PSM)")
        self.psm_disable()
        self.cfun_cycle()
        if self.wait_reg() is None:
            self.log("  wake failed: no registration")
            return False
        self.activate_pdp()
        return True

    def _log_bb(self, *a):
        """11.05e O1: a line that must reach the black box (bb_tail of the
        next rescue) even outside a mode -- the failed cycles A of 1. 11.
        left nothing there (pitfall 159)."""
        util.BB_FORCE[0] += 1
        try:
            self.log(*a)
        finally:
            util.BB_FORCE[0] -= 1

    @staticmethod
    def _urc_code(r):
        """+QMTOPEN: 0,-1 -> "-1"; +QMTCONN: 0,1,5 -> "1,5"."""
        if not r or "," not in r:
            return "?"
        return r.split(",", 1)[1].strip()[:12]

    def mqtt_connect(self, hub, device_id, username, sas, retries=3):
        """Returns timing dict or None. After a second <no URC> the module
        is woken once (a blind retry costs ~95 s). 11.05e O1: conn_why =
        why the LAST attempt failed (qmtopen:<code> / qmtopen:no_urc /
        qmtconn:<code> / qmtconn:no_urc), None after a success."""
        self.after_rdy()           # D11: a restart since -> init first
        self.mqtt_close()          # clean a stuck client (pitfall 9)
        silent = 0
        woken = False
        self.conn_why = None
        for _ in range(retries):
            t0 = time.ticks_ms()
            util.crumb("qmtopen")
            self._drain()
            self._write_all('AT+QMTOPEN=0,"%s",8883\r' % hub)
            r = self.wait_urc("+QMTOPEN:", 120)
            t_open = time.ticks_diff(time.ticks_ms(), t0) / 1000
            if not (r and r.endswith(",0")):
                self.conn_why = "qmtopen:" + (self._urc_code(r) if r
                                              else "no_urc")
                self._log_bb("  QMTOPEN failed: %s" % (r or "<no URC>"))
                if r is None:
                    silent += 1
                self.mqtt_close()
                if silent >= 2 and not woken:
                    woken = True
                    self.psm_recover()
                continue
            t1 = time.ticks_ms()
            util.crumb("qmtconn")
            self._drain()
            self._write_all('AT+QMTCONN=0,"%s","%s","%s"\r' %
                            (device_id, username, sas))
            r = self.wait_urc("+QMTCONN:", 60)
            t_conn = time.ticks_diff(time.ticks_ms(), t1) / 1000
            if r and r.replace(" ", "").endswith("0,0,0"):
                return {"t_tls_s": round(t_open, 1), "t_mqtt_s": round(t_conn, 1)}
            self.conn_why = "qmtconn:" + (self._urc_code(r) if r
                                          else "no_urc")
            self._log_bb("  QMTCONN failed: %s -- %s"
                         % (r or "<no URC>", self.net_state()))
            if r is None:
                silent += 1
            self.mqtt_close()
            if silent >= 2 and not woken:
                woken = True
                self.psm_recover()
        return None

    def _pub_final(self, line):
        """+QMTPUB result 0 / 2 ends the wait; 1 = retransmission report."""
        r = pub_result(line)
        if r == 1:
            self.log("  QMTPUB retransmission: %s" % line)
        return r in (0, 2)

    def publish(self, msg_id, topic, payload_str):
        """QoS1 publish (MQTT AN 3.2.8). Returns the latency in ms (Ctrl+Z
        written -> PUBACK) or None; self.last_pub has why/size/times (R14).
        The module can NEVER stay in '>' (U2): a payload over 4096 B is not
        sent at all, every failure after the prompt ends with Esc."""
        data = payload_str.encode() if isinstance(payload_str, str) \
            else payload_str
        n = len(data)
        lp = {"size_b": n, "why": "ok"}
        self.last_pub = lp
        if n > QMTPUB_MAX_B:
            lp["why"] = "too_big"
            self.log("!! publish: payload %d B > %d -- dropped"
                     % (n, QMTPUB_MAX_B))
            return None
        if CTRL_Z in data or ESC in data:
            lp["why"] = "bad_bytes"            # would end the input early
            self.log("!! publish: Ctrl+Z/Esc inside the payload -- dropped")
            return None
        t0 = time.ticks_ms()
        util.crumb("pub_prompt", msg_id)
        self._drain()
        self._write_all('AT+QMTPUB=0,%d,1,0,"%s"\r' % (msg_id, topic))
        if self.wait_urc(">", PUB_PROMPT_S) is None:
            lp["why"] = "no_prompt"
            self._esc()                  # a late '>' must not eat the next AT
            return None
        t1 = time.ticks_ms()
        lp["prompt_ms"] = time.ticks_diff(t1, t0)
        util.crumb("pub_write", msg_id)
        w = self._write_all(data + CTRL_Z)
        t2 = time.ticks_ms()
        lp["write_ms"] = time.ticks_diff(t2, t1)
        if w != n + 1:
            lp["why"] = "write_short"
            self._esc()
            return None
        util.crumb("pub_result", msg_id)
        r = self.wait_urc("+QMTPUB:", PUB_RESULT_S, accept=self._pub_final)
        lp["result_ms"] = time.ticks_diff(time.ticks_ms(), t2)
        res = pub_result(r) if r else None
        if res is None:
            lp["why"] = "no_result"
            self._esc()                  # harmless in command mode (bench t4)
            return None
        if res != 0:
            lp["why"] = "failed"
            return None
        return time.ticks_diff(time.ticks_ms(), t1)

    # ---------- PSM / eDRX ----------
    def cfun_state(self):
        """AT+CFUN? -> <fun> (0 / 1 / 4) or None (AT manual 2.22)."""
        v = self.payload(self.at_long("AT+CFUN?", 5), "+CFUN:")
        try:
            return int(v.split(",")[0])
        except Exception:
            return None

    def _cfun(self, fun):
        """AT+CFUN=<fun> VERIFIED by AT+CFUN? (B2). The fixed 5 s wait of
        11.03 stays; a missing answer is awaited up to the 15 s of the AT
        manual (2.22). One repetition, then '!! CFUN=n not applied' and
        False. The check comes AFTER the command: no extra wait before."""
        got = None
        self._cfun_silent = False
        util.crumb("cfun", fun)
        for attempt in (1, 2):
            r = self.at("AT+CFUN=%d" % fun, wait=CFUN_WAIT_S, expect=None)
            late = None
            answered = bool(r) and ("OK" in r or "ERROR" in r)
            if not answered:          # a URC in the buffer is not an answer
                late = self.wait_urc("OK", CFUN_MAX_S - CFUN_WAIT_S)
            got = self.cfun_state()
            self.radio_is_on = {1: True, 0: False}.get(got)   # F3
            if got == fun:
                return True
            if not answered and late is None and got is None:
                # silent module: repeating cannot help, revive() will
                self.log("!! CFUN=%d: no answer at all (module silent)" % fun)
                self._cfun_silent = True
                return False
            self.log("  CFUN=%d: CFUN? -> %s (try %d/2)" % (fun, got, attempt))
        self.log("!! CFUN=%d not applied (CFUN? -> %s)" % (fun, got))
        return False

    def cfun_cycle(self, tls=True):
        """CFUN 0->1, each step verified (B2). QMTCFG/QSSLCFG and URC
        settings are not persistent, both are restored. tls=False skips
        TLS (probe_psm: ~8 s of AT commands would fall into the window
        before PSM). Returns True when the radio is provably on."""
        self._cfun(0)
        self._sleep(3)
        # moment the radio goes ON -- registration time is measured from
        # AT+CFUN=1 (11.04: the answer comes as soon as it is there, S1)
        t_on = time.ticks_ms()
        on = self._cfun(1)
        self._radio_on_at = t_on
        self._sleep(2)
        self._drain()
        self.urc_cfg()
        if tls and getattr(self, "_ca", None):
            self.tls_setup(self._ca)
        return on

    def cfun_off(self):
        """Radio off (AT+CFUN=0, verified), nothing restored. An unpowered
        radio cannot enter PSM; CPSMS=0 applies only at the next
        registration. Returns True when the radio is provably off."""
        return self._cfun(0)

    def psm_request(self, tau_s, act_s):
        return self.psm_request_bits(enc_timer(tau_s, T3412_UNITS),
                                     enc_timer(act_s, T3324_UNITS))

    def psm_request_bits(self, tau_bits, act_bits):
        """PSM request as bit patterns (AT+CPSMS=1)."""
        return self.at('AT+CPSMS=1,,,"%s","%s"' % (tau_bits, act_bits))

    def psm_mode(self):
        """<mode> from AT+CPSMS?: 1 armed, 0 not, None unknown."""
        # 3 s: the read runs INSIDE the window before PSM
        v = self.payload(self.at_long("AT+CPSMS?", 3), "+CPSMS:")
        if v is None:
            return None
        p = v.split(",")[0].strip().strip('"')
        return int(p) if p.isdigit() else None

    def psm_network(self):
        """AT+QPSMS? -> {"nw_tau_s", "nw_act_s"}: the values SPECIFIED BY
        THE NETWORK (PSM AN 3.2.2) -- an independent read of what the
        +CEREG bits said. The manual gives no unit; its example ("86400")
        reads as seconds, verified at the desk. {} when not available;
        self.qpsms_ok says whether +QPSMS: came at all (T1: an answer with
        empty network fields = the network gave no PSM, 23001/catm)."""
        v = self.payload(self.at_long("AT+QPSMS?", 3), "+QPSMS:")
        self.qpsms_ok = v is not None
        if not v:
            return {}
        p = [x.strip().strip('"') for x in v.split(",")]
        out = {}
        try:
            if len(p) >= 4 and p[3]:
                out["nw_tau_s"] = int(p[3])
            if len(p) >= 5 and p[4]:
                out["nw_act_s"] = int(p[4])
        except ValueError:
            return {}
        return out

    def wait_psm_timer(self, seconds):
        """READ ONLY for up to `seconds`: +QPSMTIMER (T3324 started at RRC
        release). Returns {"timer_seen", "timer_tau_s", "timer_act_s",
        "t_release_s"} -- no AT is sent, the module is never delayed."""
        out = {"timer_seen": False}
        buf = ""
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < int(seconds * 1000):
            d = self._rx_all()
            if d:
                buf += d.decode("utf-8", "ignore")
                parts = buf.split("\n")
                buf = parts[-1]
                for line in parts[:-1]:
                    line = line.strip()
                    el = round(time.ticks_diff(time.ticks_ms(), t0) / 1000.0, 1)
                    if line.startswith("+QCSCON:") and \
                            line.replace(" ", "").endswith("1,0"):
                        out.setdefault("t_release_s", el)
                    if line.startswith("+QPSMTIMER:"):
                        pt = psm_timer_of(line)
                        if pt:
                            out.update({"timer_seen": True,
                                        "timer_tau_s": pt[0],
                                        "timer_act_s": pt[1]})
                            return out
            self._sleep(0.1)
        return out

    def psm_disable(self, verify=True, allow_revived=False):
        """Disable PSM and VERIFY by reading. Returns True/False.

        One retry; if still not confirmed the radio goes off (an unpowered
        radio cannot enter PSM) and False is returned -- the caller must
        NOT continue to a registration. verify=False only for paths that
        switch the radio off right after. allow_revived (S6, probe_psm
        only): a module revived here with CPSMS=0 VERIFIED returns True
        (_disable_why "revived_ok"); the caller decides by the evidence
        (last_revive["was"]) whether the point may go on."""
        util.crumb("psm_disable")
        m = None
        for attempt in (1, 2):
            self.at("AT+CPSMS=0", expect=None)
            if not verify:
                self._disable_why = None
                return True
            m = self.psm_mode()
            if m == 0:
                self._disable_why = None
                return True
            self.log("  !! CPSMS=0 not applied (CPSMS? -> %s), try %d/2"
                     % (m, attempt))
        # THREE states, not two: still armed vs cannot be read
        self._disable_why = "still_armed" if m == 1 else "no_read"
        if m is None and cfg.REVIVE_ENABLED:
            # C1: the module went deaf HERE (24. 9.). Revive it, then send
            # CPSMS=0 into a LIVE module and verify; the series still ends
            # (False), cfun_off() below now reaches a module that listens.
            rv = self.revive("psm_disable")
            ok = False
            if rv.get("ok"):
                self.at("AT+CPSMS=0", expect=None)
                ok = self.psm_mode() == 0
            self._disable_why = "revived_ok" if ok else "revived_fail"
            if ok and allow_revived:
                self.log("  PSM disabled after the revive (CPSMS? 0, was=%s)"
                         % rv.get("was"))
                return True
        self.log("  !! PSM not disabled (%s) -> radio off" % self._disable_why)
        self.cfun_off()
        return False

    def edrx_request(self, edrx_bits, ptw_bits, rat="nbiot"):
        """Vendor command with PTW (the one VF CZ really grants). Falls back
        to AT+CEDRXS on ERROR. Returns "qptwedrxs" / "cedrxs" / None."""
        self._edrx_off_ok = False          # F3: a request is pending now
        act = EDRX_ACT_TYPE.get(rat, 5)
        if self.at('AT+QPTWEDRXS=2,%d,"%s","%s"' % (act, ptw_bits, edrx_bits)) \
                is not None:
            return "qptwedrxs"
        self.log("  QPTWEDRXS(act=%d) failed -> trying CEDRXS" % act)
        if self.at('AT+CEDRXS=1,%d,"%s"' % (act, edrx_bits)) is not None:
            return "cedrxs"
        return None

    def edrx_in_use(self):
        """1 = the cell uses eDRX, 0 = not, None = unknown (AT+CEDRXRDP
        <AcT-type> 0 = "not using eDRX"). Can confirm, never refute."""
        v = self.payload(self.at("AT+CEDRXRDP", wait=1.0, expect=None),
                         "+CEDRXRDP:")
        if v is None:
            return None
        p = v.split(",")[0].strip().strip('"')
        if not p.isdigit():
            return None
        return 0 if int(p) == 0 else 1

    def _edrx_off_read(self):
        """B3: AT+CEDRXRDP must say AcT-type 0 = "not using eDRX" (AT
        manual 6.13). Desk 27. 9. (BG95, NB-IoT): CEDRXS=0 also clears the
        QPTWEDRXS request (one shared state) and CEDRXRDP is 0 at once;
        Cat-M unverified, so a second read after 2 s. No answer cannot
        refute (True)."""
        for i in (1, 2):
            if self.edrx_in_use() != 1:
                return True
            if i == 1:
                self._sleep(2)
        return False

    def _edrx_checked(self, verify):
        if not verify:
            return True
        if self._edrx_off_read():
            self._edrx_off_ok = True       # F3: provably off (CEDRXRDP)
            return True
        self._edrx_off_ok = False
        self._disable_why = "rdp_active"
        self.log("  !! eDRX still in use after CEDRXS=0 (CEDRXRDP) "
                 "-> radio off")
        self.cfun_off()
        return False

    def edrx_disable(self, verify=True):
        """Disable eDRX: the WRITE return code, then a READ of AT+CEDRXRDP
        (B3). The third try is after AT+CFUN=1: CEDRXS=0 fails with the
        radio off (pitfall 80). _disable_why "needed_cfun1" is a
        measurement of how often that happens (pitfall 91). False = not
        disabled, the radio is off."""
        util.crumb("edrx_disable")
        for attempt in (1, 2):
            if self.at("AT+CEDRXS=0") is not None or not verify:
                self._disable_why = None
                return self._edrx_checked(verify)
            self.log("  !! CEDRXS=0 returned ERROR, try %d/2" % attempt)
        self.log("  eDRX: one more try after CFUN=1 (pitfall 80)")
        self._cfun(1)
        self._sleep(2)
        if self.at("AT+CEDRXS=0") is not None:
            self._disable_why = "needed_cfun1"
            self.log("  eDRX disabled only with the radio on (pitfall 80)")
            return self._edrx_checked(verify)
        self._disable_why = "cmd_error"
        self._edrx_off_ok = False
        self.log("  !! eDRX not disabled -> radio off")
        self.cfun_off()
        return False

    def read_psm_granted(self, debug=False):
        """Granted PSM timers from AT+CEREG?. The query format wins over a
        stale URC in the buffer (pitfall 50)."""
        resp = self.at_long("AT+CEREG?", 5) or ""
        best, from_query = None, False
        for line in resp.splitlines():
            line = line.strip()
            if not line.startswith("+CEREG:"):
                continue
            p = [x.strip().strip('"') for x in line[7:].strip().split(",")]
            if not p or not p[0].isdigit():
                continue
            is_query = len(p) >= 2 and p[1].isdigit()
            bits = [x for x in p
                    if len(x) == 8 and set(x) <= {"0", "1"}]
            if debug:
                self.log("    +CEREG raw: %s  (%s, bits %d)"
                         % (line[:90], "query" if is_query else "URC",
                            len(bits)))
            if len(bits) < 2:
                continue
            if is_query:
                best, from_query = bits, True
                break
            if best is None:
                best = bits
        if not best:
            return {}
        if debug and not from_query:
            self.log("    NOTE: granted read from an URC, not a query answer")
        return {"granted_act_s": dec_timer(best[0], T3324_UNITS),
                "granted_tau_s": dec_timer(best[1], T3412_UNITS)}

    def read_edrx_granted(self, rat="nbiot"):
        """Granted eDRX/PTW: +QPTWEDRXS? first (index 3 = eDRX, 4 = PTW),
        AT+CEDRXRDP as a cross-check; a disagreement adds *_std fields."""
        g = {}
        v = self.payload(self.at("AT+QPTWEDRXS?", wait=1.0, expect=None),
                         "+QPTWEDRXS:")
        if v:
            p = [x.strip().strip('"') for x in v.split(",")]
            if len(p) >= 4 and p[3]:
                g["granted_edrx_s"] = edrx_seconds(p[3], rat)
                g["granted_edrx_bits"] = p[3]
            if len(p) >= 5 and p[4]:
                g["granted_ptw_s"] = ptw_seconds(p[4], rat)
                g["granted_ptw_bits"] = p[4]
        std = {}
        v = self.payload(self.at("AT+CEDRXRDP", wait=1.0, expect=None),
                         "+CEDRXRDP:")
        if v:
            # <AcT-type>,<Requested_eDRX>,<NW-provided_eDRX>,<PTW>;
            # AcT-type 0 = "access technology is not using eDRX"
            p = [x.strip().strip('"') for x in v.split(",")]
            if p and p[0].strip().isdigit():
                g["edrx_act_type"] = int(p[0].strip())
            if len(p) >= 3 and p[2]:
                std["granted_edrx_s"] = edrx_seconds(p[2], rat)
                std["granted_edrx_bits"] = p[2]
            if len(p) >= 4 and p[3]:
                std["granted_ptw_s"] = ptw_seconds(p[3], rat)
                std["granted_ptw_bits"] = p[3]
        if g.get("granted_edrx_s") is None:
            g.update(std)                   # vendor command gave nothing
        else:
            for k in std:
                if k.endswith("_bits"):
                    continue
                if std[k] is not None and g.get(k) != std[k]:
                    g[k + "_std"] = std[k]  # disagreement -> keep both
        return g

    def wait_rrc_release(self, timeout_s=90, t0=None, settle_s=5,
                         t0_prefix=None, poll_ms=100):
        """Wait for RRC release (+QCSCON: 1,0). Returns (s since t0, events).

        t0_prefix: a line that STARTS the stopwatch (ping answer); earlier
        releases are discarded. After a release it listens settle_s more:
        a re-connect + release means a dirty sample (events > 1).
        poll_ms is the RESOLUTION (pitfall 53); tick() stays at ~100 ms."""
        if t0 is None and not t0_prefix:
            t0 = time.ticks_ms()
        start = time.ticks_ms()
        pending = ""
        events = 0
        tick_acc = 0
        t_rel = None
        rel_at = 0
        while time.ticks_diff(time.ticks_ms(), start) < timeout_s * 1000:
            d = self._rx_all()
            if d:
                pending += d.decode("utf-8", "ignore")
                parts = pending.split("\n")
                pending = parts[-1]             # last line may be partial
                for line in parts[:-1]:
                    line = line.strip()
                    if t0_prefix and line.startswith(t0_prefix):
                        t0 = time.ticks_ms()    # the trigger restarts the window
                        t_rel = None
                        events = 0
                        continue
                    if not line.startswith("+QCSCON:"):
                        continue
                    if t0 is None:
                        continue
                    if line.replace(" ", "").endswith("1,0"):
                        events += 1
                        t_rel = time.ticks_diff(time.ticks_ms(), t0) / 1000
                        rel_at = time.ticks_ms()
                    else:
                        t_rel = None            # connection came back
            if t_rel is not None and \
                    time.ticks_diff(time.ticks_ms(), rel_at) >= settle_s * 1000:
                return t_rel, events
            time.sleep_ms(poll_ms)
            tick_acc += poll_ms
            if self.tick and tick_acc >= 100:
                tick_acc = 0
                try:
                    self.tick()
                except Exception:
                    pass
        return t_rel, events

    # ---------- inactivity timer by ping ----------
    def rrc_state(self):
        """Current RRC state from AT+QCSCON?: 0 Idle, 1 Connected, None."""
        v = self.payload(self.at("AT+QCSCON?", wait=0.8, expect=None),
                         "+QCSCON:")
        if not v:
            return None
        p = [x.strip() for x in v.split(",")]
        if len(p) < 2:
            return None
        try:
            return int(p[1])
        except ValueError:
            return None

    def wait_rrc_idle(self, timeout_s=60, step_s=2):
        """Wait for a CONFIRMED RRC Idle (step 1 of the ping method)."""
        t0 = time.ticks_ms()
        while True:
            if self.rrc_state() == 0:
                return True
            if time.ticks_diff(time.ticks_ms(), t0) >= timeout_s * 1000:
                return False
            self._sleep(step_s)

    def ping_inactivity(self, host, timeout_s=90, ping_timeout_s=32,
                        count=1, cid=1, settle_s=5, idle_wait_s=60,
                        poll_ms=10):
        """Inactivity timer by one ping. Returns (s, rrc_events, why).
        Sequence: confirmed Idle -> AT+QPING -> +QCSCON 1,1 -> +QPING
        (stopwatch starts) -> +QCSCON 1,0 (stop). Ping has one clear end,
        an MQTT teardown does not (pitfall 38).
        why: "ok" | "no_idle" | "no_ping" | "no_rrc_release"."""
        if not self.wait_rrc_idle(idle_wait_s):
            self.log("  ping: modem not in RRC Idle -- sample would be dirty")
            return None, 0, "no_idle"
        self._drain()
        self._write_all('AT+QPING=%d,"%s",%d,%d\r'
                        % (cid, host, ping_timeout_s, count))
        t, ev = self.wait_rrc_release(timeout_s, settle_s=settle_s,
                                      t0_prefix="+QPING:", poll_ms=poll_ms)
        if t is None:
            return None, ev, "no_rrc_release" if ev else "no_ping"
        return t, ev, "ok"

    # ---------- APN ----------
    def get_apn(self, cid=1):
        """APN stored in the modem NVM, or None."""
        r = self.at("AT+CGDCONT?", wait=1.0, expect=None)
        for line in (r or "").splitlines():
            line = line.strip()
            if not line.startswith("+CGDCONT:"):
                continue
            p = [x.strip().strip('"') for x in line[9:].split(",")]
            if len(p) >= 3 and p[0] == str(cid):
                return p[2]
        return None

    def set_apn(self, apn, cid=1):
        """Set the APN ONLY when different (NVM write). True = changed."""
        if not apn:
            return False
        cur = self.get_apn(cid)
        if cur == apn:
            return False
        self.log("  APN: %r -> %r" % (cur, apn))
        self.at('AT+CGDCONT=%d,"IP","%s"' % (cid, apn), expect=None)
        return True

    # ---------- operator selection ----------
    def camped_info(self):
        """AT+QNWINFO: {plmn, earfcn, tech, band, rat} of the CAMPED cell.
        Camping needs no registration -- never use it as the label."""
        v = self.payload(self.at("AT+QNWINFO", wait=1.0, expect=None),
                         "+QNWINFO:")
        out = {}
        if not v:
            return out
        p = [x.strip().strip('"') for x in v.split(",")]
        if len(p) >= 2 and p[1]:
            out["plmn"] = p[1]
        if len(p) >= 1 and p[0]:
            out["tech"] = p[0]
            r = rat_from_tech(p[0])
            if r:
                out["rat"] = r
        if len(p) >= 3 and p[2]:
            out["band"] = p[2]
        if len(p) >= 4:
            try:
                out["earfcn"] = int(p[3])
            except ValueError:
                pass
        return out

    def camped_plmn(self):
        return self.camped_info().get("plmn")

    def cops_plmn(self):
        """PLMN of the REGISTERED network from AT+COPS? (needs format 2)."""
        v = self.payload(self.at("AT+COPS?", wait=1.0, expect=None), "+COPS:")
        if not v:
            return None
        p = [x.strip().strip('"') for x in v.split(",")]
        if len(p) >= 3 and p[1].strip() == "2" and p[2].isdigit():
            return p[2]
        return None

    def registered_plmn(self):
        """PLMN with a CONFIRMED registration, or None. Three conditions:
        registered (CEREG stat 1/5, 11.05c: or CGATT 1 when CEREG n=4 is
        blind -- 14. 10. a false "unknown at the end" FINDING), numeric
        COPS?, and QNWINFO agrees."""
        if self.reg_state().get("stat") not in ("1", "5"):
            return None
        cops = self.cops_plmn()
        camp = self.camped_plmn()
        if cops and camp and cops != camp:
            self.log("  !! COPS says %s, QNWINFO %s -- label NOT filled"
                     % (cops, camp))
            return None
        return cops or camp or None

    def ping_ok(self, host="8.8.8.8", timeout_s=32, cid=1):
        """Does DATA pass? On roaming registered != usable (pitfall 54)."""
        self._drain()
        self._write_all('AT+QPING=%d,"%s",%d,1\r' % (cid, host, timeout_s))
        r = self.wait_urc("+QPING:", timeout_s + 10)
        if not r:
            return False
        try:
            return int(r.split(":", 1)[1].split(",")[0].strip()) == 0
        except (ValueError, IndexError):
            return False

    def select_plmn(self, plmn=None, act=None, timeout_s=180,
                    verify_data=False, ping_host="8.8.8.8"):
        """Select an operator and check the result.
        Returns {"ok", "t_switch_s", "plmn", "steered_to"[, "data_ok",
        "why"]}. steered_to = the network overrode the choice (a finding).
        AT+COPS=1,2 is PERSISTENT (pitfall 39). verify_data=True: success
        means DATA passes (forced PDP + one ping)."""
        t0 = time.ticks_ms()
        t = self.select_operator(plmn, act, timeout_s)
        out = {"ok": t is not None,
               "t_switch_s": round(time.ticks_diff(time.ticks_ms(), t0) / 1000, 1)}
        if t is None:
            out["why"] = "no_reg"
            return out
        got = self.registered_plmn()
        out["plmn"] = got
        if plmn and got and got != plmn:
            out["steered_to"] = got
            self.log("  steering of roaming: wanted %s, got %s" % (plmn, got))
        if not verify_data:
            out["why"] = "ok"
            return out
        pdp_ok = self.activate_pdp(force=True)
        if not pdp_ok:
            out["ok"], out["data_ok"], out["why"] = False, False, "no_pdp"
            self.log("  select %s: registration YES, PDP NO" % (plmn or "auto"))
            return out
        data_ok = self.ping_ok(ping_host)
        out["data_ok"] = data_ok
        out["ok"] = bool(data_ok)
        out["why"] = "ok" if data_ok else "no_data"
        if not data_ok:
            self.log("  select %s: registration and PDP YES, DATA NO"
                     % (plmn or "auto"))
        return out

    # ---------- GNSS ----------
    def gnss_on(self, config=None):
        """Start the GNSS receiver. Returns True on success ("504" = already
        running). It draws tens of mA -- only for the fix."""
        if config is not None:
            self.at('AT+QGPSCFG="gnssconfig",%d' % config, expect=None)
        r = self.at("AT+QGPS=1", wait=1.0, expect=None) or ""
        return "OK" in r or "504" in r

    def gnss_state(self):
        """AT+QGPS? (GNSS AN 2.2.2): 1 on, 0 off, None unknown (300 ms)."""
        v = self.payload(self.at("AT+QGPS?", wait=0.3, expect=None),
                         "+QGPS:")
        try:
            return int(v.strip()) if v is not None else None
        except ValueError:
            return None

    def gnss_off(self, tries=3):
        """AT+QGPSEND, then AT+QGPS? until +QGPS: 0 (max `tries`, 1 s
        apart). 11.05b A5 (pitfall 147): 4. 10. the engine ran 1.7 h after
        QGPSEND -- with an expired XTRA the module downloads it and starts
        GNSS by itself (GNSS AN 3.5.3). Returns {"off_ok", "off_tries"}."""
        self.at("AT+QGPSEND", wait=1.0, expect=None)
        n, st = 0, None
        while n < tries:
            n += 1
            st = self.gnss_state()
            if st == 0:
                break
            if n < tries:
                self._sleep(1)
        return {"off_ok": st == 0, "off_tries": n}

    def gnss_fix(self, timeout_s=120, step_s=5):
        """Wait for a fix. Returns {lat, lon, alt_m, hdop, sats, t_fix_s} or
        None on timeout (never wait forever).
        +QGPSLOC: <UTC>,<lat>,<lon>,<hdop>,<alt>,<fix>,<cog>,<spkm>,<spkn>,
                  <date>,<nsat>"""
        t0 = time.ticks_ms()
        while True:
            v = self.payload(self.at("AT+QGPSLOC=2", wait=1.5, expect=None),
                             "+QGPSLOC:")
            if v:
                p = [x.strip().strip('"') for x in v.split(",")]
                try:
                    out = {"lat": float(p[1]), "lon": float(p[2]),
                           "hdop": float(p[3]), "alt_m": round(float(p[4]), 1)}
                except (IndexError, ValueError):
                    out = None
                if out:
                    if len(p) >= 11:
                        try:
                            out["sats"] = int(p[10])
                        except ValueError:
                            pass
                    out["t_fix_s"] = round(
                        time.ticks_diff(time.ticks_ms(), t0) / 1000, 1)
                    return out
            if time.ticks_diff(time.ticks_ms(), t0) >= timeout_s * 1000:
                return None
            self._sleep(step_s)

    # ---------- gpsOneXTRA and sky diagnostics (GNSS AN V1.2) ----------
    def xtra_status(self):
        """XTRA state from AT+QGPSXTRADATA? (GNSS AN 2.2.9):
            +QGPSXTRADATA: <XTRA_data_durtime>,<injected_datatime>
        durtime = VALIDITY PERIOD of the file in minutes (1440/4320/10080),
        injected_datatime = START of the validity ("YYYY/MM/DD,hh:mm:ss").
        (11.02 read durtime as "minutes left" -> xtra_age_h was always 0.)
        Returns {"dur_min", "left_min", "age_h"}; left/age need a synced
        RTC and are missing otherwise. {} = no answer."""
        r = self.at("AT+QGPSXTRADATA?", wait=1.0, expect=None)
        v = self.payload(r, "+QGPSXTRADATA:")
        if not v:
            return {}
        out = {}
        try:
            dur, rest = v.split(",", 1)
            out["dur_min"] = int(dur.strip())
            d, t = rest.strip().strip('"').split(",")[:2]
            y, mo, dd = [int(x) for x in d.split("/")]
            hh, mm, ss = [int(x) for x in t.split(":")]
            start = time.mktime((y, mo, dd, hh, mm, ss, 0, 0))
            now = time.time()
            if y >= 2020 and time.localtime(now)[0] >= 2025:
                age_s = now - start
                out["age_h"] = round(max(0, age_s) / 3600.0, 1)
                out["left_min"] = int(out["dur_min"] - age_s / 60)
        except (ValueError, IndexError):
            pass
        return out

    def xtra_enable(self, on=True, file_size=None):
        """Enable/disable gpsOneXTRA; written only when different (NVM,
        takes effect after a module restart). True = changed."""
        want = 1 if on else 0
        v = self.payload(self.at("AT+QGPSXTRA?", wait=1.0, expect=None),
                         "+QGPSXTRA:")
        cur = None
        if v:
            try:
                cur = int(v.split(",")[0].strip())
            except (ValueError, IndexError):
                cur = None
        if file_size is not None:
            self.at('AT+QGPSCFG="xtrafilesize",%d' % file_size, expect=None)
        if cur == want:
            return False
        self.log("  XTRA: %s -> %s (effective after module restart)"
                 % (cur, want))
        self.at("AT+QGPSXTRA=%d" % want, wait=1.0, expect=None)
        return True

    def xtra_download(self, timeout_s=45):
        """Download the XTRA file. Returns the xtra_status() dict after it.
        The module has its OWN 35 s timer and silently starts GNSS without
        XTRA when late, so the result is checked by a query."""
        t0 = time.ticks_ms()
        self.at('AT+QGPSCFG="xtra_download",1', wait=1.0, expect=None)
        r = self.wait_urc("+QGPSURC:", timeout_s)
        err = None
        if r and "XTRA_DL" in r:
            try:
                err = int(r.rsplit(",", 1)[-1].strip())
            except ValueError:
                err = None
        # F6 (11.05): what happened goes to the gnss message
        self.last_xtra_dl = {"urc": "ok" if r and err in (0, None) else
                             (None if r is None else "err"),
                             "err": err,
                             "t_s": round(time.ticks_diff(time.ticks_ms(),
                                                          t0) / 1000.0, 1)}
        st = self.xtra_status()
        if err not in (0, None):
            self.log("  XTRA: download failed (+QGPSURC XTRA_DL,%s)" % err)
        elif r is None:
            self.log("  XTRA: no URC within %d s; status %s" % (timeout_s, st))
        return st

    def gnss_sky(self):
        """What the antenna sees: {sats_view, sats_tracked, sats_strong,
        best_cn0} from GSV (available BEFORE a fix). Visible counts are
        SUMMED over constellations; sats_strong is the deciding value."""
        resp = self.at('AT+QGPSGNMEA="GSV"', wait=1.5, expect=None)
        per_const, snrs = {}, []
        for line in (resp or "").replace("\r", "\n").split("\n"):
            if "GSV" not in line:
                continue
            body = line.split("$", 1)[-1].split("*")[0]
            p = body.split(",")
            if len(p) < 4:
                continue
            const = p[0][:2].upper()          # "GP", "GL", "GA", "GB"
            try:
                v = int(p[3])
            except ValueError:
                v = 0
            if v > per_const.get(const, 0):
                per_const[const] = v
            for i in range(4, len(p) - 3, 4):  # empty C/N0 = not tracked
                v = p[i + 3].strip()
                if v.isdigit():
                    snrs.append(int(v))
        return {"sats_view": sum(per_const.values()),
                "sats_tracked": len(snrs),
                "sats_strong": len([x for x in snrs if x >= STRONG_CN0]),
                "best_cn0": max(snrs) if snrs else 0}

    # ---------- B7: why did a registration not happen? ----------
    @staticmethod
    def _short(r, n=DIAG_TXT_B):
        """AT answer as one short line; an empty answer is recorded too."""
        r = (r or "").strip().replace("\r\n", " | ").replace("\r", "")
        return (r or "<none>")[:n]

    def reg_diag_pre(self):
        """While the radio is still on: CEREG? raw (an empty answer or a
        timeout is a finding, 27. 9. VF Cat-M), CFUN? and COPS?.
        F5 (11.05): the reject cause from the SAME CEREG? (n stays 4: AT
        manual 9.8, <cause_type>,<reject_cause> -- parsed only when there),
        AT+QENG="servingcell" raw (NOT in AT manual V2.0, seen on BG77 on
        11. 9.: RRC state, PCI, EARFCN, TAC, RSRP/RSRQ/SINR in one line --
        kept raw, an ERROR too) and AT+QCSQ (6.16)."""
        r = self.at_long("AT+CEREG?", 5)
        d = {"cereg": self._short(r),
             "cops": self._short(self.at_long("AT+COPS?", 5))}
        _st, ctype, cause = cereg_cause(r)
        if cause is not None:
            d["cause_type"], d["reject_cause"] = ctype, cause
        f = self.cfun_state()
        if f is not None:
            d["cfun"] = f
        d["qeng"] = self._short(self.at('AT+QENG="servingcell"', wait=1.0,
                                        expect=None), DIAG_QENG_B)
        d["qcsq"] = self._short(self.at("AT+QCSQ", wait=0.8, expect=None))
        # 11.05b A4: RRC state -- a module searching a cell (6. 10. TMCZ NB:
        # CEREG 0, QCSQ NOSERVICE, QENG SEARCH) vs. throttled attaches
        d["qcscon"] = self._short(self.at("AT+QCSCON?", wait=0.8,
                                          expect=None))
        return d

    def reg_diag_post(self):
        """The EMM side, readable after the radio went off: the reject
        cause of the last attach (QCFG 3.1.1.15, 3GPP 24.301) and T3402
        (QCFG 3.1.1.25, default 720 s: the back-off after repeated failed
        attaches). AT+CEER is NOT in the BG95 AT manual V2.0 (only 3GPP
        27.007): its raw answer is kept, ERROR included."""
        d = {}
        v = self.payload(self.at('AT+QCFG="emmcause"', wait=0.5,
                                 expect=None), '+QCFG: "emmcause",')
        if v and v.strip().isdigit():
            d["emmcause"] = int(v)
        v = self.payload(self.at('AT+QCFG="timer",3402', wait=0.5,
                                 expect=None), "+QCFG:")
        if v and v.strip().isdigit():
            d["t3402_s"] = int(v)
        d["ceer"] = self._short(self.at("AT+CEER", wait=0.5, expect=None))
        return d

    def reg_reject(self):
        """Registration denied? The CEREG? query with n=4 carries
        <cause_type>,<reject_cause> (AT manual, CEREG); a denied state
        without it takes the EMM cause of AT+QCFG="emmcause". Returns
        {"reg_stat"[, "reject_cause"]}."""
        stat, cause = cereg_reject(self.at_long("AT+CEREG?", 5))
        out = {}
        if stat is not None:
            out["reg_stat"] = stat
        if cause is None and stat == "3":
            v = self.payload(self.at('AT+QCFG="emmcause"', wait=0.5,
                                     expect=None), '+QCFG: "emmcause",')
            if v and v.strip().isdigit():
                cause = int(v)
        if cause is not None:
            out["reject_cause"] = cause
        return out

    # ---------- mode B/C: one PSM probe point ----------
    def _current_mean(self, seconds=1.0):
        """Mean current in mA over `seconds` (tick() runs), None without
        sampling. The reference of a PSM point (S6)."""
        d = self._current_before(self.sample, seconds)
        return d.get("i_before_ma")

    def probe_psm(self, tau_bits, act_bits, timeout_s=180, timer_wait_s=0,
                  diag_pre=True, keep_if_granted=False):
        """One PSM probe point. Returns {reg_ok, how, granted_tau_s,
        granted_act_s, nw_*, granted_src, nw_granted, ...}.

        The ORDER is a safety requirement: granted values arrive at
        registration, tens of seconds before PSM can start (inactivity +
        Active Time). Between registration and disable only the granted
        values are READ, then the radio goes off. Each step is logged
        BEFORE it runs -- a module that falls asleep leaves no later log.

        Granted values are confirmed by the datasheet sources: the +CEREG
        bits (NAS IE), AT+QPSMS? (network values, PSM AN 3.2.2) and, with
        timer_wait_s > 0 (modes C/P), +QPSMTIMER at RRC release (QCFG
        3.1.1.9) -- read-only and only when the GRANTED Active Time leaves
        >= 30 s after it (PSM_TIMER_MIN_ACT_S). T1 (11.04): granted_src =
        "qpsms" | "urc" (+QPSMTIMER) | "cereg_only"; cereg_only is NOT a
        grant (nw_granted False) -- +CEREG echoes the request on 23001/catm
        where the network gives no PSM (pitfall 123).

        S4: the series network is locked before the request (lock_target).
        S6: a module that SLEEPS inside the point (PSM POWER DOWN, or a
        quiet current >= PSM_DROP_MA below the point's reference) is woken
        by PWRKEY, CPSMS=0 is verified, and the point is "psm_entered" --
        a result, the series goes on.

        Without a registration the point carries "diag" (B7): CEREG?, CFUN?
        and COPS? BEFORE the radio goes off (only with diag_pre -- never in
        the short Active-30 window), the EMM cause, T3402 and CEER after.

        F3 (11.05): step 1/6 sends no CEDRXS=0 into a radio that is OFF
        when eDRX is provably off since step 6/6 of the previous point
        (K5 N5: 2x ERROR + CFUN=1, ~3 s per point, pitfall 80).
        keep_if_granted (mode B, 11.05): a point the network GRANTED (T1)
        returns after step 5 with out["open"] = True -- PSM armed, radio on,
        the module may sleep; the caller watches, wakes and closes it.
        keep_if_granted = "act_low" (11.05a): also a grant QPSMS? did not
        confirm (T1b "unconfirmed" -- +QPSMTIMER or the sleep decides while
        watching); only a REFUSED grant (cereg_only) is closed at once."""
        try:
            return self._probe_psm(tau_bits, act_bits, timeout_s,
                                   timer_wait_s, diag_pre, keep_if_granted)
        finally:
            self._i_point_ma = None

    def _probe_psm(self, tau_bits, act_bits, timeout_s, timer_wait_s,
                   diag_pre, keep_if_granted=False):
        util.crumb("psm_point", 1)
        skip = self._edrx_off_ok and self.radio_is_on is False
        if skip:
            self.log("  PSM step 1/6: eDRX off since step 6/6 of the previous "
                     "point, radio off -- CEDRXS=0 skipped (F3)")
            self._disable_why = None
        else:
            self.log("  PSM step 1/6: eDRX off (network grants only one of "
                     "them)")
            if not self.edrx_disable():
                # radio already off inside edrx_disable()
                return {"reg_ok": False, "disable_ok": False,
                        "why": "edrx_disable_failed",
                        "disable_why": getattr(self, "_disable_why", None)}
        # keep step 1 result: step 6 calls edrx_disable() again (pitfall 91)
        pre_why = getattr(self, "_disable_why", None)
        # S4: the series network, locked BEFORE anything is requested
        lk = self.ensure_lock()
        if lk == "drift":
            cur = self.cops_read()[1]
            self.log("  PSM: the module is on %s, not on the series network "
                     "-- point not measured (plmn_drift)" % cur)
            return {"reg_ok": False, "disable_ok": True, "why": "plmn_drift",
                    "plmn": cur, "lock": lk}
        # S6: the point's reference current (awake, radio on)
        self._i_point_ma = self._current_mean(1.0)
        util.crumb("psm_point", 2)
        self.log("  PSM step 2/6: CPSMS=1 TAU=%s ACT=%s" % (tau_bits, act_bits))
        self.psm_request_bits(tau_bits, act_bits)
        util.crumb("psm_point", 3)
        self.log("  PSM step 3/6: cfun_cycle (registration applies the request)")
        # this point's URCs only (S5/S6)
        self.last_psm_timer = None
        self.last_cereg_urc = None
        self.psm_down_at = None
        self.rrc_rel_at = None
        self.cereg_blind = False
        self._blind_diag_done = False
        self._cereg_raw = None
        cfun_ok = self.cfun_cycle(tls=False)
        t_on = getattr(self, "_radio_on_at", None)
        util.crumb("psm_point", 4)
        if not cfun_ok and getattr(self, "_cfun_silent", False):
            # B2: silent even to CFUN? -- waiting for +CEREG only delays
            # step 6, where psm_disable() revives the module
            self.log("  PSM step 4/6: skipped -- the module is silent")
            det = {"t": None, "how": "silent"}
        else:
            self.log("  PSM step 4/6: waiting for +CEREG -- the window to "
                     "sleep RUNS from here (max %d s)" % timeout_s)
            # the timeout must be SHORTER than the window (callers check)
            det = self.wait_reg_urc(timeout_s, log_every_s=30)
        t_reg, how = det["t"], det["how"]
        out = {"reg_ok": t_reg is not None, "how": how,
               "req_tau_s": dec_timer(tau_bits, T3412_UNITS),
               "req_act_s": dec_timer(act_bits, T3324_UNITS),
               "req_tau_bits": tau_bits, "req_act_bits": act_bits,
               "cfun_ok": cfun_ok}
        if skip:
            out["edrx_pre_skip"] = True
        if lk in ("locked", "failed"):
            out["lock"] = lk
        util.crumb("psm_point", 5)
        if t_reg is not None:
            if det.get("t_register_s") is not None:
                out["t_register_s"] = det["t_register_s"]
            g = det.get("granted") or {}
            if g.get("granted_tau_s") is not None \
                    or g.get("granted_act_s") is not None:
                out.update(g)          # the +CEREG that said "registered"
                out["bits_src"] = "urc" if how == "urc" else "cereg"
            else:
                g = self.read_psm_granted()
                if g:
                    out.update(g)
                    out["bits_src"] = "cereg"
            self._confirm_granted(out)
            # ONE line in this window: while armed it also goes to flash
            self.log("  PSM step 5/6: registered in %.2f s (%s), granted "
                     "TAU=%s s Active=%s s nw_match=%s"
                     % (t_reg, how, out.get("granted_tau_s"),
                        out.get("granted_act_s"), out.get("nw_match")))
            ga = out.get("granted_act_s")
            if timer_wait_s > 0 and ga is not None \
                    and ga >= PSM_TIMER_MIN_ACT_S:
                out.update(self.wait_psm_timer(min(timer_wait_s, ga - 30)))
        else:
            self.log("  PSM step 5/6: no registration detected -- trying granted")
            out.update(self.read_psm_granted())
            if diag_pre:
                out["diag"] = self.reg_diag_pre()         # B7, radio still on
        if self.last_psm_timer and "timer_seen" not in out:
            out.update({"timer_seen": True,
                        "timer_tau_s": self.last_psm_timer[0],
                        "timer_act_s": self.last_psm_timer[1]})
        if keep_if_granted and out["reg_ok"]:
            self._grant_src(out)
            if out.get("nw_granted") is True or (
                    keep_if_granted == "act_low"
                    and out.get("granted_src") == "unconfirmed"):
                out.update({"open": True, "t_on": t_on, "pre_why": pre_why,
                            "edrx_disable_ok": True})
                self.log("  PSM step 6/6 deferred: granted (%s) -- the "
                         "module may SLEEP now (%s)"
                         % (out.get("granted_src"),
                            "ACT_LOW" if keep_if_granted == "act_low"
                            else "mode B, 11.05"))
                self._reg_flags(out)
                return out
        return self.psm_point_close(out, t_on, pre_why)

    def psm_point_close(self, out, t_on=None, pre_why=None):
        """Step 6/6 of a PSM point: CPSMS=0 verified, eDRX off, the camped
        cell, radio OFF; why and granted_src. Also closes an open point of
        mode B that did not sleep (11.05). 11.05c A3: every command of the
        step with its answer time and a short answer, then one AT+CFUN? ->
        out["diag"]["step6"] -- the "quiet floor" of 6. and 13. 10. on TMCZ
        Cat-M (K15: CFUN=0 and a late answer?). Behaviour unchanged."""
        self._trace = []
        try:
            out = self._psm_point_close(out, t_on, pre_why)
            self.at("AT+CFUN?", wait=1.0, expect=None)
        finally:
            tr, self._trace = self._trace, None
        if tr:
            out.setdefault("diag", {})["step6"] = "|".join(tr)[:STEP6_B]
        self._reg_flags(out)
        return out

    def _psm_point_close(self, out, t_on=None, pre_why=None):
        out.pop("open", None)
        t_on = out.pop("t_on", t_on)
        pre_why = out.pop("pre_why", pre_why)
        util.crumb("psm_point", 6)
        self.log("  PSM step 6/6: CPSMS=0 + CEDRXS=0 + CFUN=0 (radio off)")
        ok = self.psm_disable(allow_revived=True)
        if ok and self._disable_why == "revived_ok":
            by = self._psm_evidence(t_on)
            if by:
                self._psm_entered(out, by, t_on)
            else:
                # deaf, not asleep: the 11.03 stop stays
                self.log("  !! PSM not disabled (revived_ok, no PSM "
                         "evidence) -> radio off")
                self.cfun_off()
                ok = False
        if out.get("timer_seen"):
            out["timer_match"] = (
                out.get("timer_tau_s") == out.get("granted_tau_s")
                and out.get("timer_act_s") == out.get("granted_act_s"))
        out["disable_ok"] = ok
        if not ok:
            # radio already off; the series ends (the caller must stop)
            out["why"] = "psm_disable_failed"
            out["disable_why"] = getattr(self, "_disable_why", None)
            self.log("  !! PSM could not be provably disabled -- STOP")
            return out
        if self._disable_why == "revived_ok":
            out["disable_why"] = "revived_ok"
        # eDRX disable HERE while the radio still runs (pitfall 80)
        out["edrx_disable_ok"] = self.edrx_disable()
        why = getattr(self, "_disable_why", None) or pre_why
        if why and why != "revived_ok":
            out["edrx_disable_why"] = why
        # camped network is read only now, after the request is gone
        camp = self.camped_info()
        if camp.get("plmn"):
            out["plmn"] = camp["plmn"]
        if camp.get("earfcn") is not None:
            out["earfcn"] = camp["earfcn"]
        self.cfun_off()
        self.log("  PSM done, radio off -- the module cannot sleep now")
        if not out["reg_ok"]:
            out.setdefault("diag", {}).update(self.reg_diag_post())
            self.log("  PSM: no registration, diag %s" % (out["diag"],))
        if out.get("psm_entered") and out.get("psm_by") == "urc" \
                and out.get("nw_granted") is None:
            out["nw_granted"] = True       # PSM POWER DOWN, values unread
        self._grant_src(out)
        if out.get("psm_entered") and not out.get("nw_granted"):
            # 11.05b A1 (pitfall 146): quiet on the floor, but nothing of
            # the NETWORK says PSM (no QPSMS? values, no +QPSMTIMER, no
            # PSM POWER DOWN) -- 6. 10. TMCZ Cat-M. PSM, a silent PSM or
            # the module off look the same here: no grant, no values.
            out["psm_entered"] = False
            out["psm_silent"] = True
            out["why"] = "psm_silent"
            self.log("  PSM: floor without a network grant (%s, %s) -- "
                     "psm_silent, not a grant" % (out.get("granted_src"),
                                                  out.get("psm_by")))
        else:
            out["why"] = "psm_entered" if out.get("psm_entered") \
                else psm_why(out)
        return out

    def _psm_evidence(self, t_on):
        """S6: did the module SLEEP in this point? "urc" (PSM POWER DOWN
        after AT+CFUN=1), the revive's S8 verdict ("current"), or None."""
        d = self.psm_down_at
        if d is not None and t_on is not None and time.ticks_diff(d, t_on) >= 0:
            return "urc"
        rv = self.last_revive or {}
        if rv.get("was") == "psm":
            return rv.get("was_by") or "current"
        return None

    def _psm_entered(self, out, by, t_on):
        """S6: the point is a result -- PSM was granted AND entered. Granted
        values from the URCs of the point (S5) when the reads missed them."""
        out["psm_entered"] = True
        out["psm_by"] = by
        if self.psm_down_at is not None and t_on is not None:
            out["t_to_psm_s"] = round(
                time.ticks_diff(self.psm_down_at, t_on) / 1000.0, 1)
        c = self.last_cereg_urc
        if out.get("granted_tau_s") is None and out.get("granted_act_s") is None \
                and c is not None and t_on is not None \
                and time.ticks_diff(c[2], t_on) >= 0:
            out["granted_act_s"], out["granted_tau_s"] = c[0], c[1]
            out["bits_src"] = "urc"
        if out.get("granted_tau_s") is None \
                and out.get("granted_act_s") is None:
            # awake again, still registered: the timers of THIS registration
            g = self.read_psm_granted()
            if g:
                out.update(g)
                out["bits_src"] = "cereg_wake"
                self._confirm_granted(out)
        if out.get("granted_tau_s") is not None \
                or out.get("granted_act_s") is not None:
            if not out.get("reg_ok"):
                out["reg_ok"], out["how"] = True, "psm"
        self.log("  PSM: the module SLEPT inside the point (%s, t_to_psm=%s s)"
                 " -- psm_entered, CPSMS=0 verified, the series goes on"
                 % (by, out.get("t_to_psm_s")))

    def _grant_src(self, out):
        """T1: WHO confirms the granted PSM. qpsms = the network values of
        AT+QPSMS?, urc = +QPSMTIMER, cereg_only = QPSMS? ANSWERED without
        network values and no +QPSMTIMER (the +CEREG bits alone echo the
        request, pitfall 123) = NOT granted; unconfirmed = QPSMS? gave no
        answer at all -- neither granted nor refused, nw_granted stays
        unset (a lost read must not claim "the network gives no PSM").
        11.05b A1 (pitfall 146): a sleep proves a grant only with the URC
        PSM POWER DOWN (psm_by "urc"); a quiet current alone does not."""
        if out.get("granted_tau_s") is None and out.get("granted_act_s") is None:
            return
        if out.get("granted_src") != "qpsms":
            out["granted_src"] = "urc" if out.get("timer_seen") \
                else "cereg_only" if out.get("qpsms_ok") else "unconfirmed"
        ok = out["granted_src"] in ("qpsms", "urc") or bool(
            out.get("psm_entered") and out.get("psm_by") == "urc")
        if out["granted_src"] == "unconfirmed" and not ok:
            return
        out["nw_granted"] = ok

    def _confirm_granted(self, out):
        """Cross-check the granted values with AT+QPSMS? (one read, ~0.3 s).
        nw_match: both sources agree. On a disagreement both are kept; when
        the bits were missing, the network values fill in. Network values
        present = granted_src "qpsms" (T1)."""
        nw = self.psm_network()
        out["qpsms_ok"] = bool(getattr(self, "qpsms_ok", False))
        if not nw:
            return
        out["granted_src"] = "qpsms"
        gt, ga = out.get("granted_tau_s"), out.get("granted_act_s")
        nt, na = nw.get("nw_tau_s"), nw.get("nw_act_s")
        if gt is None and ga is None:
            if nt is not None or na is not None:
                out["granted_tau_s"], out["granted_act_s"] = nt, na
            return
        out["nw_match"] = (nt == gt and na == ga)
        if not out["nw_match"]:
            out.update(nw)

    def probe_psm_retry(self, tau_bits, act_bits, timeout_s=180, retries=0,
                        timer_wait_s=0, keep_if_granted=False):
        """probe_psm() retried ONLY on reg_timeout (a rejection repeats)."""
        r = self.probe_psm(tau_bits, act_bits, timeout_s, timer_wait_s,
                           keep_if_granted=keep_if_granted)
        attempt = 1
        while attempt <= retries and r.get("why") == "reg_timeout":
            attempt += 1
            self.log("  PSM: registration not detected -> try %d/%d"
                     % (attempt, retries + 1))
            r = self.probe_psm(tau_bits, act_bits, timeout_s, timer_wait_s,
                               keep_if_granted=keep_if_granted)
        r["attempts"] = attempt
        return r

    def probe_psm_seconds(self, tau_s, act_s, timeout_s=180, retries=0,
                          timer_wait_s=0, keep_if_granted=False):
        """Same safe sequence with the request in seconds (mode B)."""
        return self.probe_psm_retry(enc_timer(tau_s, T3412_UNITS),
                                    enc_timer(act_s, T3324_UNITS),
                                    timeout_s, retries, timer_wait_s,
                                    keep_if_granted)

    # ---------- 11.05: real PSM sleep (mode B), power-off floor -----------
    def pdp_ip(self, cid=1):
        """IP of the PDP context from AT+CGPADDR (AT manual, 3GPP 27.007),
        or None. E5: the same address after a PSM wake = no new attach
        (HW design 3.4.2: "remains registered ... no need to re-attach")."""
        v = self.payload(self.at("AT+CGPADDR=%d" % cid, wait=1.0,
                                 expect=None), "+CGPADDR:")
        if not v:
            return None
        p = [x.strip().strip('"') for x in v.split(",")]
        return p[1] if len(p) >= 2 and p[1] and p[1] != "0.0.0.0" else None

    def dns_probe(self, host, cid=1, timeout_s=20):
        """D6: AT+QIDNSGIP (TCP/IP AN 2.3.14): OK, then +QIURC: "dnsgip",
        <result>,<IP_count>,<ttl> and one +QIURC: "dnsgip","<ip>" per
        address. The time to the header. Returns {"dns_ok", "dns_ms",
        "dns_n"[, "dns_err"]}."""
        tag = '+QIURC: "dnsgip"'
        st = {"a": 0}

        def line(x):
            if x == "ERROR" or "CME ERROR" in x:
                st["err"] = "error"
                return True
            if not x.startswith(tag):
                return False
            p = x.split(",")
            if "res" not in st and len(p) >= 4:
                try:
                    st["res"], st["n"] = int(p[1]), int(p[2])
                except ValueError:
                    st["err"] = "parse"
                    return True
                st["t"] = time.ticks_ms()
            elif len(p) == 2:
                st["a"] += 1
            return "res" in st and (st["res"] != 0 or st["a"] >= st["n"])
        self._drain()
        t0 = time.ticks_ms()
        self._write_all('AT+QIDNSGIP=%d,"%s"\r' % (cid, host))
        self.read_lines(line, timeout_s)
        out = {"dns_ok": st.get("res") == 0 and st.get("n", 0) > 0}
        if "t" in st:
            out["dns_ms"] = time.ticks_diff(st["t"], t0)
            out["dns_n"] = st["n"]
        if st.get("res"):
            out["dns_err"] = st["res"]
        elif "err" in st:
            out["dns_err"] = st["err"]
        elif "res" not in st:
            out["dns_err"] = "timeout"
        return out

    def ping_probe(self, host, n=3, each_s=4, cid=1):
        """D6: AT+QPING (TCP/IP AN 2.3.11): one +QPING: 0,"<ip>",<bytes>,
        <ms>,<ttl> (or +QPING: <err>) per ping, then +QPING: <finresult>[,
        <sent>,<rcvd>,<lost>,<min>,<max>,<avg>]. Returns {"rtt_min_ms",
        "rtt_avg_ms", "rtt_max_ms", "rtt_lost", "rtt_sent"} or {"rtt_err"}."""
        st = {"k": 0}

        def line(x):
            if x == "ERROR" or "CME ERROR" in x:
                st["err"] = "error"
                return True
            if not x.startswith("+QPING:"):
                return False
            p = [v.strip().strip('"') for v in x[7:].split(",")]
            if len(p) == 7:
                try:
                    st["fin"] = [int(v) for v in p]
                except ValueError:
                    st["err"] = "parse"
                return True
            if len(p) == 1 and st["k"] >= n:
                st["err"] = p[0]                  # a final error code
                return True
            st["k"] += 1
            return False
        self._drain()
        self._write_all('AT+QPING=%d,"%s",%d,%d\r' % (cid, host, each_s, n))
        self.read_lines(line, n * each_s + 6)
        f = st.get("fin")
        if f and f[0] == 0:
            return {"rtt_sent": f[1], "rtt_lost": f[3], "rtt_min_ms": f[4],
                    "rtt_max_ms": f[5], "rtt_avg_ms": f[6]}
        if f:
            return {"rtt_err": f[0]}
        return {"rtt_err": st.get("err", "timeout")}

    def mqtt_sub(self, msg_id, topic, timeout_s=15):
        """D8: AT+QMTSUB (MQTT AN 3.2.6) QoS 1 -> +QMTSUB: 0,<id>,<result>,
        <granted QoS>. True only for result 0 and QoS 0/1 (128 = refused)."""
        self._drain()
        self._write_all('AT+QMTSUB=0,%d,"%s",1\r' % (msg_id, topic))
        r = self.wait_urc("+QMTSUB:", timeout_s)
        try:
            p = [int(x) for x in r.split(":", 1)[1].split(",")]
        except Exception:
            return False
        return len(p) >= 3 and p[2] == 0 and (len(p) < 4 or p[3] in (0, 1))

    def urc_lines(self):
        """READ ONLY: complete lines waiting now (no AT is ever written --
        pitfall 75; a module in PSM has the UART disconnected anyway, HW
        design 6.4). The unfinished tail is kept for the next call."""
        d = self._rx_all()
        if not d:
            return []
        lines = (self._urc_tail + d.decode("utf-8", "ignore")).split("\n")
        self._urc_tail = lines.pop()[-URC_TAIL_B:]
        return [x.strip() for x in lines if x.strip()]

    def psm_wake(self, init=True):
        """Wake a module sleeping in PSM by PWRKEY (HW design 3.4.2; 550 ms
        is our choice inside 500-650 ms, pitfall 86). S7: the pwrkey budget.
        After the answer: init() (COPS format, URCs -- a PSM wake looks like
        a restart to the AT layer, pitfall 121) and the SSL/MQTT contexts
        (not persistent, pitfall 3). init=False (ACT_LOW): nothing after
        the answer -- the caller sends CPSMS=0 FIRST (granted Active 2 s)
        and runs init() itself. Returns {"ok", "pulse_ms", "pulse_valid",
        "rdy", "t_wake_answer_s"[, "stop"]}."""
        util.crumb("b_sleep", 4)
        out = {"ok": False}
        if not (cfg.PWRKEY_ENABLED and cfg.PWRKEY_PIN is not None):
            out["stop"] = "no_pwrkey"
            return out
        if not self._pulse_ok("pwrkey"):
            out["stop"] = "rate_limited"
            self.rate_limited = True
            return out
        self.log("  PSM wake: PWRKEY %d ms" % cfg.PWRKEY_PULSE_MS)
        t_p = time.ticks_ms()
        self.wake_at = t_p
        w = self._pulse(min(int(cfg.PWRKEY_PULSE_MS), int(cfg.PWRKEY_MAX_MS)))
        out["pulse_ms"] = w
        out["pulse_valid"] = w is not None and \
            PULSE_OK_MS[0] <= w <= PULSE_OK_MS[1]
        out["rdy"] = self._listen(10, "RDY")[0]
        if self._await_at(t_p, WAKE_ANSWER_S):
            out["ok"] = True
            out["t_wake_answer_s"] = round(
                time.ticks_diff(time.ticks_ms(), t_p) / 1000.0, 1)
            if init:
                self.init(pulse=False)
                if getattr(self, "_ca", None):
                    self.tls_setup(self._ca)
        self.log("  PSM wake: ok=%s rdy=%s answer %s s"
                 % (out["ok"], out["rdy"], out.get("t_wake_answer_s")))
        return out

    def wait_registered(self, timeout_s=30):
        """Seconds until CEREG? says 1/5 (polling) or None -- after a wake
        the query is the only source (the URC <n> may be reset)."""
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < timeout_s * 1000:
            if self.is_registered():
                return round(time.ticks_diff(time.ticks_ms(), t0) / 1000.0, 1)
            self._sleep(0.5)
        return None

    def power_down(self, timeout_s=65):
        """AT+QPOWD=1 (normal power down, AT manual 11.1): the module
        detaches and says POWERED DOWN within 60 s (1.8: 65 s). Only READ
        after it. True = POWERED DOWN seen. Used for the board floor."""
        util.crumb("calib", 1)
        self.log("  QPOWD=1: module off (board floor calibration)")
        self._drain()
        self._write_all("AT+QPOWD=1\r")
        seen = self._listen(timeout_s, "POWERED DOWN")[0]
        self.radio_is_on = False
        self._edrx_off_ok = False
        return seen

    def power_on(self):
        """PWRKEY 550 ms from power-off (HW design 3.6.1: 500-1000 ms), RDY,
        AT (as after RESET_N: ~16 s on the desk), init(). S7: the pwrkey
        budget. Returns {"ok", "rdy", "pulse_ms", "t_answer_s"[, "stop"]}."""
        util.crumb("calib", 3)
        out = {"ok": False}
        if not self._pulse_ok("pwrkey"):
            out["stop"] = "rate_limited"
            self.rate_limited = True
            return out
        t_p = time.ticks_ms()
        out["pulse_ms"] = self._pulse(min(int(cfg.PWRKEY_PULSE_MS),
                                          int(cfg.PWRKEY_MAX_MS)))
        out["rdy"] = self._listen(15, "RDY")[0]
        if self._await_at(t_p, RESET_ANSWER_S):
            out["ok"] = self.init(pulse=False)
            out["t_answer_s"] = round(
                time.ticks_diff(time.ticks_ms(), t_p) / 1000.0, 1)
        self.log("  power on: ok=%s rdy=%s" % (out["ok"], out["rdy"]))
        return out

    def qsclk_on(self):
        """AT+QSCLK=1 -- the LAST command: without MAIN_DTR the UART is deaf
        from here, only RESET_N brings it back (pitfalls 94, 122). The
        answer is read once, nothing else is written."""
        self._drain()
        self._write_all("AT+QSCLK=1\r")
        self._sleep(0.3)
        return b"OK" in self._rx_all()

    def reset_wake(self):
        """RESET_N 2.5 s (HW design 3.7) -> RDY -> AT -> init(): the exit
        from QSCLK=1 (pitfall 122). S7: the reset budget. A new attach
        follows (reattach = True is the known price)."""
        out = {"ok": False}
        if not self._pulse_ok("reset"):
            out["stop"] = "rate_limited"
            self.rate_limited = True
            return out
        t_p = time.ticks_ms()
        out["reset_ms"] = self.reset_pulse()
        out["rdy"] = self._listen(15, "RDY")[0]
        if self._await_at(t_p, RESET_ANSWER_S):
            out["ok"] = self.init(pulse=False)
            out["t_wake_answer_s"] = round(
                time.ticks_diff(time.ticks_ms(), t_p) / 1000.0, 1)
        return out

    def probe_edrx(self, edrx_bits, ptw_bits, rat="nbiot", timeout_s=180,
                   flush_psm=False):
        """One eDRX probe point. Returns {reg_ok, req_cmd, granted_edrx_s,
        granted_ptw_s, why, ...}.

        flush_psm=True: a registration with PSM cancelled BEFORE the eDRX
        request (the network grants PSM XOR eDRX, pitfall 65). Registration
        is detected from the URC (pitfall 78). S4: the series network is
        locked before the request."""
        util.crumb("edrx_point")
        if not self.psm_disable():
            return {"reg_ok": False, "disable_ok": False,
                    "why": "psm_disable_failed"}
        if flush_psm:
            self.log("  eDRX: registration with PSM cancelled (flush) first")
            self.cfun_cycle(tls=False)
            self.wait_reg_urc(timeout_s)
        lk = self.ensure_lock()
        if lk == "drift":
            cur = self.cops_read()[1]
            self.log("  eDRX: the module is on %s, not on the series network "
                     "-- point not measured (plmn_drift)" % cur)
            return {"reg_ok": False, "disable_ok": True, "why": "plmn_drift",
                    "plmn": cur, "lock": lk}
        cmd = self.edrx_request(edrx_bits, ptw_bits, rat)
        self.cfun_cycle(tls=False)
        det = self.wait_reg_urc(timeout_s, log_every_s=30)
        t_reg = det["t"]
        out = {"reg_ok": t_reg is not None, "req_cmd": cmd or "none",
               "reg_how": det.get("how"), "disable_ok": True}
        if lk in ("locked", "failed"):
            out["lock"] = lk
        if t_reg is None:
            # B7: PSM is off here, no window to sleep -- read it all
            out["diag"] = self.reg_diag_pre()
            out["diag"].update(self.reg_diag_post())
        if t_reg is not None:
            if det.get("t_register_s") is not None:
                out["t_register_s"] = det["t_register_s"]
            out.update(self.read_edrx_granted(rat))
            # PLMN + EARFCN at EVERY point (a drift mid-series is visible)
            camp = self.camped_info()
            if camp.get("plmn"):
                out["plmn"] = camp["plmn"]
            if camp.get("earfcn") is not None:
                out["earfcn"] = camp["earfcn"]
        amb = EDRX_AMBIG.get(rat, ())
        out["edrx_table_ambiguous"] = bool(
            edrx_bits in amb or out.get("granted_edrx_bits") in amb)
        # why has FOUR states (pitfall 88)
        if t_reg is None:
            out["why"] = "reg_timeout"
        elif cmd is None:
            out["why"] = "cmd_error"      # module did not accept the request
        elif out.get("granted_edrx_s") is not None:
            out["why"] = "ok"
        elif out.get("edrx_act_type") == 0:
            out["why"] = "not_used"       # the cell does not use eDRX
        else:
            out["why"] = "rejected"       # registered, network gave nothing
        return out

    def probe_restore(self, timeout_s=180):
        """Back to normal after probing: PSM off, registration, PDP. Only
        then is publishing safe. CEDRXS=0 is NOT sent here: the radio is
        off after step 6/6 and it would always fail (pitfall 80). S4: the
        lock of the series is checked once registered."""
        util.crumb("restore")
        if not self.at_ready(tries=2):
            self.revive("restore")          # C2: deaf before restoring
        if not self.psm_disable():
            self.log("  probe_restore: disable not applied -> CFUN cycle and "
                     "second try")
            self.cfun_cycle(tls=False)
            self.psm_disable()
        if not self.cfun_cycle():
            self.revive("cfun")             # B2: the radio did not come on
        ok = self.wait_reg(timeout_s) is not None
        self.last_restore_diag = None
        if ok:
            if self.ensure_lock() == "drift":
                self.log("  !! probe_restore: the module is not on the "
                         "series network")
            self.activate_pdp()
        else:
            self.log("  probe_restore: registration after probing failed")
            d = self.reg_diag_pre()
            d.update(self.reg_diag_post())
            self.last_restore_diag = d      # B7, goes out as mode_fail
            self.log("  probe_restore: diag %s" % (d,))
        return ok

    # ---------- state transition (the ONLY place for COPS and iotopmode) --
    def enter_state(self, plmn, rat, timeout_s=180, pin=True,
                    verify_data=False, ping_host="8.8.8.8", arm=None):
        """Switch to (plmn, rat) and READ what came out.

        Order is a safety requirement:
          1) PSM and eDRX off (CPSMS=0 applies at the next registration);
          2) AT+COPS=0 -- a manual lock carries <AcT> (pitfall 64);
          3) iotopmode + CFUN cycle + registration from the URC;
          4) only NOW the manual lock with the matching <AcT>;
          5) verification BY READING -- the module is the authority.
        arm: optional flash flag writer (a manual lock is persistent).
        Returns {ok, plmn, rat, want_plmn, want_rat, match, t_state_s,
        [t_register_s], why, [steered_to], pinned, pdp_ok, ...}."""
        util.crumb("enter_state")
        t0 = time.ticks_ms()
        out = {"want_plmn": plmn, "want_rat": rat, "ok": False, "why": "?",
               "pinned": False}
        if rat not in RAT_MODES:
            out["why"] = "bad_rat"
            return out
        # 1) widest safe starting point
        self.psm_disable()
        self.edrx_disable()
        # 2) cancel a manual lock BEFORE changing technology
        if self.cops_mode() != 0:
            self.log("  state: cancelling manual operator lock (carries AcT)")
            self.at_long("AT+COPS=0", 60)
        # 3) technology + registration
        cur = self.get_rat_cfg()
        if cur != rat:
            self.log("  state: iotopmode %s -> %s" % (cur, rat))
            self.at('AT+QCFG="iotopmode",%d,1' % RAT_MODES[rat],
                    wait=1.0, expect=None)
        self.cfun_cycle()
        det = self.wait_reg_urc(timeout_s)
        if det["t"] is None:
            out["why"] = "no_reg"
            out.update(self.reg_reject())   # B4: denied? with which cause
            out["t_state_s"] = round(
                time.ticks_diff(time.ticks_ms(), t0) / 1000, 1)
            out["rat"] = self.current_rat() or self.get_rat_cfg()
            out["plmn"] = self.registered_plmn()
            out["match"] = False
            self.log("  state: registration on %s/%s failed after %.0f s"
                     % (plmn, rat, out["t_state_s"]))
            return out
        if det.get("t_register_s") is not None:
            out["t_register_s"] = det["t_register_s"]
        out["reg_how"] = det.get("how")
        # 4) network lock (only AFTER the technology)
        if pin and plmn:
            got = self.registered_plmn()
            if arm:
                arm("cops:%s" % plmn)
            act = RAT_ACT.get(rat)
            if self.select_operator(plmn, act, timeout_s) is None:
                # lock failed: keep measuring on auto, the label follows
                # what the module reports (a finding, not an error)
                self.log("  state: lock on %s (we were on %s) failed "
                         "-> AT+COPS=0" % (plmn, got))
                self.at_long("AT+COPS=0", 60)
                self.wait_reg(timeout_s)
            else:
                out["pinned"] = True
        # 5) VERIFY BY READING
        net = self.net_info()
        out["plmn"] = net.get("oper") or self.registered_plmn()
        out["registered"] = bool(net.get("registered"))
        # without a label keep the camped cell (EARFCN tells the story)
        if not out["plmn"] and net.get("camped_plmn"):
            out["camped_plmn"] = net["camped_plmn"]
            if net.get("camped_earfcn") is not None:
                out["camped_earfcn"] = net["camped_earfcn"]
        out["rat"] = net.get("rat") or self.current_rat() or self.get_rat_cfg()
        out["match"] = bool(plmn and out["plmn"] == plmn
                            and out["rat"] == rat)
        if plmn and out["plmn"] and out["plmn"] != plmn:
            out["steered_to"] = out["plmn"]
            self.log("  state: FINDING -- wanted %s, module reports %s"
                     % (plmn, out["plmn"]))
        if out["rat"] and out["rat"] != rat:
            self.log("  state: FINDING -- wanted RAT %s, module reports %s"
                     % (rat, out["rat"]))
        pdp_ok = self.activate_pdp()
        out["pdp_ok"] = pdp_ok
        if not pdp_ok:
            out["why"] = "no_pdp"
        elif verify_data:
            out["data_ok"] = self.ping_ok(ping_host)
            out["why"] = "ok" if out["data_ok"] else "no_data"
        else:
            out["why"] = "ok"
        out["ok"] = out["why"] == "ok"
        out["t_state_s"] = round(
            time.ticks_diff(time.ticks_ms(), t0) / 1000, 1)
        return out

    def unpin(self, timeout_s=180):
        """Cancel a manual network lock (persistent across restarts)."""
        if self.cops_mode() == 0:
            return True
        self.log("  cancelling network lock (AT+COPS=0)")
        self.at_long("AT+COPS=0", 60)
        return self.wait_reg(timeout_s) is not None

    def widest(self, timeout_s=180):
        """WIDEST setting: auto operator, both RATs, no PSM, no eDRX -- the
        only configuration known to work anywhere. True = registered."""
        self.log("  widest setting: iotopmode=2 + AT+COPS=0")
        self.psm_disable()
        self.edrx_disable()
        self.at('AT+QCFG="iotopmode",2,1', wait=1.0, expect=None)
        self.at_long("AT+COPS=0", 60)
        self.cfun_cycle()
        if self.wait_reg(timeout_s) is None:
            self.log("  widest setting: NO registration")
            return False
        self.activate_pdp()
        self.log("  widest setting: network %s, RAT %s"
                 % (self.registered_plmn(), self.current_rat()))
        return True

    # ---------- QuecLocator (cell position, fallback of mode G) ----------
    def qlbs_token(self, token=None):
        """Read or set the QuecLocator token (persistent). Returns the token
        (asterisks when set) or None."""
        if token:
            self.at('AT+QLBSCFG="token","%s"' % token, wait=1.0, expect=None)
        v = self.payload(self.at('AT+QLBSCFG="token"', wait=1.0, expect=None),
                         '+QLBSCFG: "token",')
        if v is None:
            return None
        v = v.strip().strip('"')
        return v or None

    def qlbs(self, timeout_s=60, token=None):
        """Position from the cell network (QuecLocator). Returns a dict,
        never None; src="qlbs" keeps it apart from GNSS. Needs an active
        PDP context (HTTP to www.queclocator.com)."""
        t = self.qlbs_token(token)
        if not t:
            self.log("  QLBS: no token -> service not tried")
            return {"why": "no_token"}
        self.at('AT+QLBSCFG="asynch",0', wait=1.0, expect=None)
        self.at('AT+QLBSCFG="latorder",1', wait=1.0, expect=None)
        self.at('AT+QLBSCFG="timeout",%d' % max(10, min(120, int(timeout_s))),
                wait=1.0, expect=None)
        t0 = time.ticks_ms()
        r = self.at_long("AT+QLBS", timeout_s + 10)
        v = self.payload(r, "+QLBS:")
        if v is None:
            line = self.wait_urc("+QLBS:", 10)   # some FW answer as URC
            v = line[6:].strip() if line else None
        dt = round(time.ticks_diff(time.ticks_ms(), t0) / 1000, 1)
        if not v:
            self.log("  QLBS: no answer in %.1f s" % dt)
            return {"why": "no_reply", "t_s": dt}
        p = [x.strip().strip('"') for x in v.split(",")]
        try:
            code = int(p[0])
        except (ValueError, IndexError):
            return {"why": "bad_reply", "t_s": dt}
        if code != 0 or len(p) < 3:
            # 10000 not found, 10002 unknown token, 10004/10008 daily limit
            self.log("  QLBS: error %d in %.1f s" % (code, dt))
            return {"why": "err_%d" % code, "t_s": dt}
        try:
            lat, lon = float(p[1]), float(p[2])
        except ValueError:
            return {"why": "bad_coords", "t_s": dt}
        out = {"lat": round(lat, 6), "lon": round(lon, 6), "src": "qlbs",
               "t_s": dt}
        self.log("  QLBS: %.5f, %.5f in %.1f s" % (lat, lon, dt))
        return out
