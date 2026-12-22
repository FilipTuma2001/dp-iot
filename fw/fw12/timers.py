# timers.py -- the codecs of the 3GPP timers (pure functions).
# Role: T3412 (TAU) and T3324 (Active) bits <-> seconds (TS 24.008
#   10.5.7.4a / 10.5.7.3), the encodable values and their neighbours, the
#   eDRX cycle and PTW tables per RAT (NB-S1 / WB-S1 differ), the timers in
#   +CEREG / +QPSMTIMER answers.
# Does not: talk AT, decide what to request (mode_*, c_points).
# Public: T3412_UNITS, T3324_UNITS, TAU_MAX_CEIL_S, enc_timer, dec_timer,
#   enc_exact, t3412_ext_ok, tau_encodable, next_tau_above, prev_tau_below,
#   prev_act_below, edrx_seconds, ptw_seconds, clamp_of, psm_timer_of.
# Called by: at, atparse, mdm_reg, mdm_psm, mdm_probe, b_watch, mode_b,
#   c_points, c_run, mode_c, startup.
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
TAU_MAX_CEIL_S = 3456000       # the firmware NEVER requests more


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
    320 h x 0-31? VF Cat-M grants decihours (2160, 5760, 6120,
    6480 s) that only the legacy T3412 holds -- then CEREG n=4 is blind
    (12 of 12 points). None for None."""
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


def edrx_seconds(bits, rat="nbiot"):
    """4-bit eDRX cycle code -> seconds for the RAT."""
    return (EDRX_NB if rat == "nbiot" else EDRX_WB).get(bits)


def ptw_seconds(bits, rat="nbiot"):
    """4-bit PTW code -> seconds for the RAT."""
    try:
        return round((int(bits, 2) + 1) * PTW_STEP.get(rat, 2.56), 2)
    except (ValueError, TypeError):
        return None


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


def psm_timer_of(line):
    """"+QPSMTIMER: <TAU_timer>,<T3324_timer>" (seconds) -> (tau, act)."""
    try:
        p = line.split(":", 1)[1].split(",")
        return int(p[0].strip()), int(p[1].strip())
    except (IndexError, ValueError):
        return None
