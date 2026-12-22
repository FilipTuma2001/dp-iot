# sleepdet.py -- PSM / eDRX detection from the current (no fixed threshold).
# No absolute current threshold; a pure module: no UART, I2C or flash.
# Role: Bins (100 ms mean + max of the current, allocated once, a pool
#   allocated at import), the idle reference and the event threshold of
#   the same run, analyze() -> the evidence E1-E3 (+ E4 timing) and the
#   verdict of a PSM watch, analyze_edrx(), idle_period(), floor_stats().
# Does not: sample or watch (b_watch), wake the module (mode_b).
# Public: Bins, analyze, verdict, analyze_edrx, idle_period, bins_median,
#   floor_stats, pool_free, SENSOR_LSB_MA, SENSOR_MA, sensor_ma, REF_*,
#   ENTRY_TOL_*; selftest()
#   for the REPL on the Pico (import sleepdet; sleepdet.selftest()).
# Called by: b_watch, mode_b, mode_g.
try:
    from array import array
except ImportError:                    # pragma: no cover
    array = None


# Pure module: no UART, no I2C, no flash -- the caller feeds samples and
# URC times. It runs the same on the Pico (MicroPython) and on a PC (tests
# over the desk CSVs, logs/bench_2026-09-29/).

# The level of the current depends on the PLACE (coverage, CE level, paging
# period) and on the BOARD (Waveshare floor 17.3 mA, board 2A another one),
# so the verdict stands on evidence that does not:
#   E1  URC "PSM POWER DOWN" (QCFG "psm/urc",1) -- the module says so
#   E2  the current steps down to the HARDWARE floor (a property of the
#       board, calibrated once per piece) -- or, without it, relative to
#       the idle reference of the same run
#   E3  silence: no radio event for >= Q_PSM (60 s and 3x the DRX period
#       measured in the reference) -- the event threshold is relative to
#       the spikes of the same run
#   E4  timing: the step at t_rel + T3324 granted (written, no verdict)
#   E5  after the wake: same IP, no new attach (written by the caller)
# The ONLY absolute numbers here are the sensor LSB and times. Every
# feature goes to the data as a number: thresholds can be recomputed in the
# analysis without new firmware.

# MEMORY (pitfall 142): the first real sleep once died with
# "allocating 16384 bytes" -- the first version built lists of floats over
# ~2 600 bins
# and sorted them (a float is a heap object on the Pico, a list over 2 048
# items wants one 16 kB block). Now NOTHING here grows with the number of
# bins: the bins stay in two arrays('H') allocated ONCE at the cap (integers
# in 0.01 / 0.1 mA), medians and percentiles are EXACT order statistics
# found by narrowing a 32-bucket histogram over the integers (a few passes,
# no list, no sort), events and bursts are generators re-run per pass.
# analyze() gives the same dict as that list version on every desk CSV and
# transform (test_q_1105a); analyze_edrx() the same verdict, bursts and
# period (a float edge of the list version moved its spike threshold by
# < 0.1 mA). Peak < 8 kB
# for 4 000 bins; selftest() runs it on the Pico with no free block
# over ~2 kB.

# 2x MemoryError "allocating 7240 bytes" in B at ~236 kB free -- the heap
# was FRAGMENTED, no
# 7.2 kB hole left after days of running. The two big arrays now come from a
# POOL allocated at import (the heap is clean then); a second instance at
# the same time, or a pool lost at import, allocates as before, and a
# MemoryError there falls back to twice the bin width (half the arrays).


BIN_MS = 100              # one bin = mean + max of the samples in 100 ms
MAX_BINS = 4000           # Bins.for_watch(): longer watches get wider bins
# --- E3: events and silence ------------------------------------------------
N_LSB = 20                # event floor: 20 LSB (INA219: 2 mA) -- a sensor
                          # property, never a property of the place
SPIKE_FRAC = 0.4          # event = above floor + 0.4 x median spike height
NOISE_K = 6               # spike candidate: max - mean above med + 6 MAD
MERGE_BINS = 1            # event bins closer than this = one event
Q_PSM_MIN_S = 60          # silence that counts (krok7 / bench precedent)
DRX_MULT = 3              # ... and at least 3 DRX periods
GAP_MULT = 2              # ... and twice the longest gap of the run before
                          # it: a sleeping eDRX module (QSCLK=1, bursts every
                          # 81.9 s) was silent 60.3 s at the end of the desk
                          # desk watch -- silence relative to the run itself
REF_EVENTS_MIN = 3        # a reference without events proves nothing
REF_SETTLE_S = 3.0        # skip after the RRC release
REF_MARGIN_S = 5.0        # stop before the expected PSM entry
REF_MIN_S = 10.0          # shorter reference = no reference
# --- E2: step to the floor ---------------------------------------------------
E2_RATIO = 0.7            # relative mode (no hw_floor): drop >= 70 %
DELTA_FRAC = 0.1          # tolerance: 10 % of the idle-to-floor span (the
                          # QPOWD floor and the PSM floor may differ a bit;
                          # same order as the 3 mA drift check of the floor)
PLATO_MIN_S = 10.0        # a shorter plateau proves nothing
PLATO_SKIP_BINS = 2       # edges of the plateau excluded
# --- E4 ----------------------------------------------------------------------
ENTRY_TOL_MIN_S = 30.0    # the "none" deadline: t_exp + max(30, 0.2 T3324)
ENTRY_TOL_FRAC = 0.2
# --- eDRX ---------------------------------------------------------
BURST_GAP_S = 5.0         # a gap this long starts a new burst
EDRX_TOL = 0.2            # burst period vs the GRANTED cycle, +-20 %

# the LSB of the current of each sensor (cfg.SENSOR_ID): INA219 cal 4096
# = 100 uA; INA228 of board 2A = 1.36533 A / 2^19 = 2.604 uA (SLYS021A
# eq. 3, SPEC_fw12_1 B2)
SENSOR_LSB_MA = {"ina219_5v": 0.1, "ina228_3v3": 0.0026}
# The mA levels OTHER modules judge by depend on what the sensor sees: the
# INA219 of the dev kit the whole node at 5 V (board floor 17.3 mA, awake
# 47-56 mA), the INA228 of board 2A only the modem branch at 3.3 V.
#   psm_drop   a PSM module draws >= this much less than awake (mdm_power,
#              c_points; pitfall 95: a difference, not a level)
#   gnss_leak  the GNSS engine left on: the window above the combo
#              reference (mode_g, mode_a)
#   a_ref_min  a cycle-A mean below it = no awake module (mode_g)
# An unknown SENSOR_ID uses the dev kit row.
SENSOR_MA = {
    "ina219_5v": {"psm_drop": 10, "gnss_leak": 20.0, "a_ref_min": 25.0},
    # estimate, tuned on the board in 12.3: BG95 HD V1.3 tab. 40 (3.8 V):
    # PSM 3.89 uA, idle without QSCLK 14.3-18.9 mA, sleep + DRX 1.49-1.89
    # mA, sleep + eDRX 0.63-0.67 mA; the card's boost from 3.3 V on top
    "ina228_3v3": {"psm_drop": 5, "gnss_leak": 10.0, "a_ref_min": 8.0},
}


def sensor_ma(name, sensor=None):
    """SENSOR_MA[sensor or cfg.SENSOR_ID][name] (dev kit row by default)."""
    if sensor is None:
        try:
            import config
            sensor = getattr(config, "SENSOR_ID", "ina219_5v")
        except ImportError:                          # pragma: no cover
            sensor = "ina219_5v"
    row = SENSOR_MA.get(sensor) or SENSOR_MA["ina219_5v"]
    return row[name]

VERDICTS = ("confirmed", "current_only", "urc_only", "none", "unclear",
            "not_requested", "not_tried")

# the ONE reusable buffer of the order statistics (32 counters)
NBUCKET = 32
_HIST = array('I', bytes(4 * NBUCKET)) if array is not None else \
    [0] * NBUCKET
LARGEST_BUF_B = [4 * NBUCKET]          # selftest(): the largest buffer here
FRAG_CAP = 1024           # selftest(): at most 1 024 pieces of 1 kB


# =========================================================================
#  BINS -- the online part (the Pico feeds it sample by sample)
# =========================================================================
def _zeros(n):
    """array('H') of n zeros in ONE allocation of its final size (no append
    = no reallocation, no fragmentation; MicroPython and CPython both build
    an array from raw bytes)."""
    if array is None:                                 # pragma: no cover
        return [0] * n
    return array('H', bytes(2 * n))


# the pool of the two arrays of the longest watch,
# allocated ONCE here while the heap is clean. Bins() takes it when free;
# release() gives it back (callers: finally). POOL_BINS = the longest watch
# at 100 ms that B can have: T3324 is granted in 2 s / 1 min / 6 min steps,
# 120 s is the last one at 100 ms (90 + 120 + 30 + 120 s = 3620 bins + 20),
# longer ones get wider bins (for_watch) -- 2 x 7280 B, not 2 x 8000 B (the
# RAM it costs). config.BINS_POOL = False switches it off (allocation
# per watch, with the fallback below).
POOL_BINS = 3640
_POOL_BUSY = [False]


def _pool_wanted():
    try:
        import config
        return getattr(config, "BINS_POOL", True)
    except ImportError:                              # pragma: no cover
        return True


try:
    _ON = array is not None and _pool_wanted()
    _POOL_MEAN = _zeros(POOL_BINS) if _ON else None
    _POOL_MAX = _zeros(POOL_BINS) if _ON else None
except MemoryError:                                  # pragma: no cover
    _POOL_MEAN = _POOL_MAX = None


def pool_free():
    """Is the pool there and free? (tests, selftest)"""
    return _POOL_MEAN is not None and not _POOL_BUSY[0]


class Bins:
    """Samples -> bins (mean, max): array('H') in 0.01 mA (mean) and 0.1 mA
    (max), 4 B per bin, BOTH ALLOCATED ONCE AT THE CAP (append used to grow
    them in steps). Samples beyond the cap are dropped (full = True)."""

    def __init__(self, bin_ms=BIN_MS, cap=MAX_BINS, pool=True):
        self.bin_ms = bin_ms
        self.cap = max(1, int(cap))
        self.pooled = False
        self.fallback = False   # built with twice the bin width
        if pool and self.cap <= POOL_BINS and pool_free():
            # the pool is not zeroed -- only [0:n] is ever read
            _POOL_BUSY[0] = True
            self.pooled = True
            self._mean, self._max = _POOL_MEAN, _POOL_MAX
        else:
            self._mean = _zeros(self.cap)
            self._max = _zeros(self.cap)
        self.n = 0              # closed bins
        self.full = False
        self._k = 0             # index of the open bin
        self._sum = 0.0
        self._cnt = 0
        self._mx = 0.0

    @classmethod
    def for_watch(cls, seconds):
        """Bins for a watch of up to `seconds`: 100 ms while it fits
        MAX_BINS, otherwise the next wider multiple of 100 ms. A MemoryError
        (no pool, no hole) -> gc, then twice the bin
        width = half the arrays, fallback True; a second one goes up."""
        ms = BIN_MS
        while int(seconds * 1000) // ms + 20 > MAX_BINS:
            ms += BIN_MS
        try:
            return cls(ms, int(seconds * 1000) // ms + 20)
        except MemoryError:
            import gc
            gc.collect()
            b = cls(2 * ms, int(seconds * 1000) // (2 * ms) + 20)
            b.fallback = True
            return b

    def release(self):
        """Give the pool back (idempotent). The bins are unusable
        after it -- call it when the analysis is done, in a finally."""
        if self.pooled:
            self.pooled = False
            _POOL_BUSY[0] = False
            self._mean = self._max = None

    def _put(self, mean_ma, max_ma):
        if self.n >= self.cap:
            self.full = True
            return
        self._mean[self.n] = max(0, min(65535, int(round(mean_ma * 100))))
        self._max[self.n] = max(0, min(65535, int(round(max_ma * 10))))
        self.n += 1

    def add(self, t_ms, i_ma):
        """One sample at t_ms (from the start of the watch). Returns True
        when a bin was closed (the caller ticks / reads the UART then)."""
        k = int(t_ms) // self.bin_ms
        closed = False
        while k > self._k:
            if self._cnt:
                self._put(self._sum / self._cnt, self._mx)
            elif self.n:                              # a gap: repeat
                if self.n < self.cap:
                    self._mean[self.n] = self._mean[self.n - 1]
                    self._max[self.n] = self._mean[self.n - 1] // 10
                    self.n += 1
                else:
                    self.full = True
            else:
                self._put(i_ma, i_ma)
            self._k += 1
            self._sum, self._cnt, self._mx = 0.0, 0, 0.0
            closed = True
        self._sum += i_ma
        self._cnt += 1
        if i_ma > self._mx or self._cnt == 1:
            self._mx = i_ma
        return closed

    def close(self):
        if self._cnt:
            self._put(self._sum / self._cnt, self._mx)
            self._k += 1
            self._sum, self._cnt, self._mx = 0.0, 0, 0.0

    def __len__(self):
        return self.n

    def mean(self, k):
        return self._mean[k] / 100.0

    def mx(self, k):
        return self._max[k] / 10.0

    def t(self, k):
        return k * self.bin_ms / 1000.0

    def dt(self):
        return self.bin_ms / 1000.0


# =========================================================================
#  ORDER STATISTICS without a list
# =========================================================================
def _kth(src, k, n=None):
    """The k-th smallest (0-based) integer of src() -- a function that
    returns a FRESH iterator over the values. Exact: a 32-bucket histogram
    over [lo, hi] is narrowed to the bucket holding rank k until one value
    is left (~4 passes for 16-bit data). No list, no sort. None when empty."""
    lo = hi = None
    cnt = 0
    for v in src():
        if lo is None or v < lo:
            lo = v
        if hi is None or v > hi:
            hi = v
        cnt += 1
    if not cnt or k < 0 or k >= cnt:
        return None
    h = _HIST
    while lo < hi:
        w = (hi - lo) // NBUCKET + 1
        for i in range(NBUCKET):
            h[i] = 0
        for v in src():
            if lo <= v <= hi:
                h[(v - lo) // w] += 1
        i = 0
        while k >= h[i]:
            k -= h[i]
            i += 1
        lo = lo + i * w
        hi = min(hi, lo + w - 1)
    return lo


def _count(src):
    c = 0
    for _v in src():
        c += 1
    return c


def _pct_u(src, p, n):
    """The list version's _pct (sorted()[min(n - 1, int(n * p))]) as an
    integer."""
    return _kth(src, min(n - 1, int(n * p)))


def _median_f(src, n, scale, conv=None):
    """The list version's _median over the values src() / scale -- the same
    float (the mean of the two middle values for an even n). conv(v) turns the
    integer back into the exact float the list version sorted, when it
    differs."""
    if not n:
        return None
    c = conv or (lambda v: v / scale)
    if n % 2:
        return c(_kth(src, n // 2))
    return (c(_kth(src, n // 2 - 1)) + c(_kth(src, n // 2))) / 2.0


def _sigma_f(src, n, scale):
    """The list version's _sigma (two passes, the same float operations in
    the same order) over src() / scale; also returns the plain sum."""
    if n < 2:
        s = 0.0
        for v in src():
            s += v / scale
        return 0.0, (s if n else 0.0)
    s = 0
    for v in src():
        s = s + v / scale
    m = s / n
    q = 0
    for v in src():
        x = v / scale - m
        q = q + x * x
    return (q / (n - 1)) ** 0.5, s


def _r(v, d=2):
    return None if v is None else round(v, d)


# =========================================================================
#  REFERENCE and EVENTS
# =========================================================================
def _window(b, t0, t1):
    """Bin indexes with t0 <= t < t1."""
    n = len(b)
    k0 = max(0, int(t0 / b.dt() + 0.5)) if t0 is not None else 0
    k1 = min(n, int(t1 / b.dt())) if t1 is not None else n
    return range(k0, max(k0, k1))


def reference(b, ks, lsb_ma):
    """Idle reference of THIS run: levels, noise and spike heights.
    Returns {"i_idle_med", "i_idle_p10", "floor", "spike_h", "noise",
    "ok"} -- ok False when the window is empty. No list: every
    statistic is an order statistic over the integers of the bins."""
    n = len(ks)
    if not n:
        return {"ok": False}
    mm, xx = b._mean, b._max

    def means():
        for k in ks:
            yield mm[k]
    floor_u = _pct_u(means, 0.10, n)
    floor = floor_u / 100.0
    idle = _median_f(means, n, 100.0)

    # d = max - mean in 0.01 mA: D = 10 max - mean (an integer)
    def dd():
        for k in ks:
            yield xx[k] * 10 - mm[k]
    med_d = _median_f(dd, n, 100.0)
    # |d - med_d| -- med_d may end in .5 (even n): twice the values stay
    # integers, |2D - 2 med_d| / 200 = |d - med_d|
    m2 = int(round(med_d * 200))

    def ad():
        for k in ks:
            v = 2 * (xx[k] * 10 - mm[k]) - m2
            yield v if v >= 0 else -v
    mad = _median_f(ad, n, 200.0) or 0.0
    noise = med_d + NOISE_K * max(mad, lsb_ma)

    # spike candidates: max - floor above the noise
    def hh():
        for k in ks:
            if xx[k] / 10.0 - floor > noise:
                yield xx[k] * 10 - floor_u
    nc = _count(hh)
    # back to the list version's float: b.mx(k) - floor
    # (max = (v + floor_u) / 10)
    sh = _median_f(hh, nc, 100.0,
                   lambda v: ((v + floor_u) // 10) / 10.0 - floor) \
        if nc else None
    return {"ok": True, "i_idle_med": idle, "i_idle_p10": floor,
            "floor": floor, "noise": noise, "spike_h": sh, "n_cand": nc}


def threshold(ref, lsb_ma):
    """Event threshold ABOVE the running floor: max(N_LSB x LSB, 0.4 x the
    median spike height of the reference) -- relative to the run."""
    h = ref.get("spike_h")
    base = N_LSB * lsb_ma
    if h is None:
        return max(base, ref.get("noise") or 0.0)
    return max(base, SPIKE_FRAC * h)


def events(b, thr, floor0):
    """Events over the whole run (a GENERATOR): a bin whose max is
    more than thr above the running floor (it falls with the bin means,
    bench_1103a._watch). Bins closer than MERGE_BINS form one event.
    Yields (k0, k1, peak_raw): first bin, the bin after the last one, the
    max in 0.1 mA. b.t(k0) / b.t(k1) are the times of the list version."""
    mm, xx = b._mean, b._max
    floor = floor0
    s = e = pk = -1
    last_k = -10
    for k in range(len(b)):
        m = mm[k] / 100.0
        if m < floor:
            floor = m
        if xx[k] / 10.0 - floor > thr:
            if s >= 0 and k - last_k <= MERGE_BINS + 1:
                e = k + 1
                if xx[k] > pk:
                    pk = xx[k]
            else:
                if s >= 0:
                    yield s, e, pk
                s, e, pk = k, k + 1, xx[k]
            last_k = k
    if s >= 0:
        yield s, e, pk


# =========================================================================
#  PSM
# =========================================================================
def analyze(b, plan, hw_floor_ma=None, lsb_ma=0.1, v_bus=None, tick=None):
    """Features + verdict of one PSM observation.

    b      Bins of the whole watch (t = 0 at its start)
    plan   {"t_rel_s": RRC release (s, from +QCSCON / +QPSMTIMER) or None,
            "t3324_s": GRANTED Active Time or None,
            "e1_t_s": PSM POWER DOWN time or None,
            "ref": (t0, t1) explicit reference window (desk data), optional}
    hw_floor_ma  the board's calibrated floor (calib.json) or None
    tick   called between the passes (the watchdog of the Pico)
    Returns the features of the watch + e1/e2/e3 + verdict."""
    tk = tick or _no_tick
    n = len(b)
    end = b.t(n)
    t_rel = plan.get("t_rel_s")
    t3324 = plan.get("t3324_s")
    e1_t = plan.get("e1_t_s")
    f = {"observe_s": _r(end, 1), "t_rel_s": _r(t_rel, 1),
         "t3324_s": t3324, "e1_urc": e1_t is not None, "e1_t_s": _r(e1_t, 1),
         "hw_floor_ma": _r(hw_floor_ma)}
    # --- reference window: idle DRX between RRC release and T3324 end ----
    if plan.get("ref"):
        r0, r1 = plan["ref"]
    else:
        r0 = (t_rel if t_rel is not None else 0.0) + REF_SETTLE_S
        if t_rel is not None and t3324:
            r1 = t_rel + t3324 - REF_MARGIN_S
        elif e1_t is not None:
            r1 = e1_t - REF_MARGIN_S
        else:
            r1 = r0 + Q_PSM_MIN_S
    ks = _window(b, r0, r1)
    ref = reference(b, ks, lsb_ma) if (r1 - r0) >= REF_MIN_S else {"ok": False}
    tk()
    f["ref_s"] = _r(max(0.0, r1 - r0), 1)
    if not ref.get("ok"):
        # no idle reference of this run: nothing relative to compare to
        ref = reference(b, range(n), lsb_ma) if n else {"ok": False}
        ref["ok"] = False
        tk()
    thr = threshold(ref, lsb_ma) if ref.get("floor") is not None else \
        N_LSB * lsb_ma
    floor0 = ref.get("floor") if ref.get("floor") is not None else \
        (b.mean(0) if n else 0.0)
    # --- one pass over the events: count, the last one, the gaps ---------
    n_ev = n_ref = 0
    last_e = None
    prev_s = None
    gap_max = 0.0
    for s, e, _pk in events(b, thr, floor0):
        n_ev += 1
        if prev_s is not None:
            g = b.t(s) - b.t(prev_s)          # the float of the list version
            if g > gap_max:
                gap_max = g
        prev_s = s
        last_e = e
        if r0 <= b.t(s) < r1:
            n_ref += 1
    tk()

    def ref_gaps():
        p = None
        for s, _e, _pk in events(b, thr, floor0):
            if r0 <= b.t(s) < r1:
                if p is not None:
                    yield s - p
                p = s
    # the list version's gaps were b.t(s_i) - b.t(s_i-1); in whole bins exact
    drx = _median_f(ref_gaps, n_ref - 1, 1000.0 / b.bin_ms) \
        if n_ref >= 2 else None
    tk()
    q_psm = max(Q_PSM_MIN_S, DRX_MULT * drx) if drx else Q_PSM_MIN_S
    f.update({"i_idle_med_ma": _r(ref.get("i_idle_med")),
              "i_idle_p10_ma": _r(ref.get("i_idle_p10")),
              "thr_ma": _r(floor0 + thr), "thr_rel_ma": _r(thr),
              "spike_h_ma": _r(ref.get("spike_h")),
              "drx_period_s": _r(drx), "q_psm_s": _r(q_psm, 1),
              "ref_events": n_ref, "events": n_ev})
    # --- E3: silence until the end ---------------------------------------
    last_end = b.t(last_e) if n_ev else 0.0
    silence = end - last_end
    q_psm = max(q_psm, GAP_MULT * gap_max)
    f["q_psm_s"] = _r(q_psm, 1)
    f["gap_max_s"] = _r(gap_max, 1)
    f["e3_silence_s"] = _r(silence, 1)
    ref_ok = bool(ref.get("ok")) and n_ref >= REF_EVENTS_MIN
    f["ref_ok"] = ref_ok
    e3 = (silence >= q_psm) if ref_ok else None
    # --- E2 (+ E4): the plateau after the last event ---------------------
    e2 = _plateau(b, f, ref, n_ev, last_end, hw_floor_ma, lsb_ma, v_bus,
                  t_rel, t3324, tk)
    f["e2"] = e2
    f["e3"] = e3
    f["verdict"] = verdict(f["e1_urc"], e2, e3)
    return f


def _plateau(b, f, ref, n_ev, last_end, hw_floor_ma, lsb_ma, v_bus, t_rel,
             t3324, tk):
    """E2: the plateau after the last event against the board floor (abs)
    or the idle reference of the run (relative); E4: when the current
    settled on it; the sleep energy. Writes into f, returns e2 (None = no
    plateau long enough or no idle reference)."""
    n = len(b)
    k0 = int(last_end / b.dt() + 0.5) + PLATO_SKIP_BINS if n_ev else \
        PLATO_SKIP_BINS
    pk = range(k0, max(k0, n - 1))
    npl = len(pk)
    mm = b._mean

    def plato():
        for k in pk:
            yield mm[k]
    e2 = None
    if npl * b.dt() >= PLATO_MIN_S and ref.get("i_idle_med") is not None:
        i_pl = _median_f(plato, npl, 100.0)
        sig, s_pl = _sigma_f(plato, npl, 100.0)
        tk()
        idle = ref["i_idle_med"]
        f["i_plato_ma"] = _r(i_pl)
        f["plato_sigma_ma"] = _r(sig, 3)
        f["drop_ma"] = _r(idle - i_pl)
        i_min_u = 65535
        for k in range(n):
            if mm[k] < i_min_u:
                i_min_u = mm[k]
        i_min = i_min_u / 100.0
        if hw_floor_ma is not None:
            span = idle - hw_floor_ma
            delta = max(3 * sig, 2 * lsb_ma, DELTA_FRAC * max(0.0, span))
            e2 = i_pl <= hw_floor_ma + delta
            f["e2_mode"] = "abs"
            f["drop_ratio"] = _r((idle - i_pl) / span, 3) if span > 0 else None
        else:
            span = idle - i_min
            delta = max(3 * sig, 2 * lsb_ma)
            ratio = (idle - i_pl) / span if span > 0 else 0.0
            e2 = ratio >= E2_RATIO and i_pl < ref["i_idle_p10"] - delta
            f["e2_mode"] = "relative"
            f["drop_ratio"] = _r(ratio, 3)
        f["delta_ma"] = _r(delta)
        # --- E4: when did the current settle on the plateau? -------------
        t_entry = None
        lim = i_pl + delta
        k = max(0, k0 - PLATO_SKIP_BINS)
        while k < n:
            if mm[k] / 100.0 <= lim:
                t_entry = b.t(k)
                break
            k += 1
        f["t_entry_s"] = _r(t_entry, 1)
        if t_entry is not None and t_rel is not None and t3324:
            f["t_entry_err_s"] = _r(t_entry - (t_rel + t3324), 1)
        if v_bus:
            f["e_sleep_mj"] = _r(s_pl * b.dt() * v_bus, 1)
    else:
        f["e2_mode"] = "abs" if hw_floor_ma is not None else "relative"
    return e2


def _no_tick():
    pass


def verdict(e1, e2, e3):
    """E1-E3 -> the verdict. E4/E5 never change it. A combination the table
    does not name is "unclear" (e.g. URC + drop while events go on)."""
    if e1 and e2 and e3:
        return "confirmed"
    if e2 and e3 and not e1:
        return "current_only"
    if e1 and e2 is False:
        return "urc_only"
    if not e1 and e3 is False:
        return "none"
    return "unclear"


# =========================================================================
#  eDRX
# =========================================================================
def _bursts(b, thr, floor0, t_from):
    """Bursts (a generator): events from t_from on, closer than
    BURST_GAP_S = one burst. Yields (t0, t1) in s as the list version did."""
    cur = None
    for s, e, _pk in events(b, thr, floor0):
        t0, t1 = b.t(s), b.t(e)
        if t0 < t_from:
            continue
        if cur is not None and t0 - cur[1] < BURST_GAP_S:
            cur[1] = t1
        else:
            if cur is not None:
                yield cur[0], cur[1]
            cur = [t0, t1]
    if cur is not None:
        yield cur[0], cur[1]


def analyze_edrx(b, plan, hw_floor_ma=None, lsb_ma=0.1, tick=None):
    """Bursts of a sleeping eDRX module. plan: {"edrx_s": GRANTED cycle,
    "ptw_s": granted PTW, "ref": (t0, t1) idle reference or None}.
    Burst period within +-20 % of the GRANTED cycle = "on". No list
    proportional to the bins or bursts."""
    tk = tick or _no_tick
    n = len(b)
    if plan.get("ref"):
        ks = _window(b, plan["ref"][0], plan["ref"][1])
    else:
        ks = range(n)
    ref = reference(b, ks, lsb_ma)
    tk()
    thr = threshold(ref, lsb_ma) if ref.get("ok") else N_LSB * lsb_ma
    t_from = plan["ref"][1] if plan.get("ref") else 0.0
    fl0 = ref.get("floor") or 0.0
    nb = 0
    for _x in _bursts(b, thr, fl0, t_from):
        nb += 1
    # periods and spans in 10 us steps: integers for the order statistics
    # (t of the list version is k x bin_ms / 1000 -- at most 3 decimals)

    def periods():
        p = None
        for t0, _t1 in _bursts(b, thr, fl0, t_from):
            if p is not None:
                yield int(round((t0 - p) * 100000))
            p = t0

    def spans():
        for t0, t1 in _bursts(b, thr, fl0, t_from):
            yield int(round((t1 - t0) * 100000))
    per = _median_f(periods, nb - 1, 100000.0) if nb > 1 else None
    span = _median_f(spans, nb, 100000.0) if nb else None
    tk()
    out = {"edrx_bursts": nb, "edrx_period_s": _r(per),
           "edrx_ptw_s": _r(span), "thr_rel_ma": _r(thr)}
    g = plan.get("edrx_s")
    if per and g and nb >= 2 and abs(per - g) <= EDRX_TOL * g:
        out["edrx_verdict"] = "on"
    elif not nb:
        out["edrx_verdict"] = "no_events"
    else:
        out["edrx_verdict"] = "unclear"
    # level between the bursts, only relative (no absolute level)
    if nb:
        k_from = int(t_from / b.dt())
        mm = b._mean

        def between():
            it = _bursts(b, thr, fl0, t_from)
            w = None
            for k in range(k_from, n):
                # the window of the next burst (as _window(x0-dt, x1+dt))
                while w is None or k >= w[1]:
                    try:
                        x = next(it)
                    except StopIteration:
                        w = (n + 1, n + 1)
                        break
                    w = (max(0, int((x[0] - b.dt()) / b.dt() + 0.5)),
                         min(n, int((x[1] + b.dt()) / b.dt())))
                if not (w[0] <= k < w[1]):
                    yield mm[k]
        nbw = _count(between)
        if nbw:
            i_b = _median_f(between, nbw, 100.0)
            out["i_between_ma"] = _r(i_b)
            if plan.get("ref") and ref.get("ok") and hw_floor_ma is not None:
                span_i = ref["i_idle_med"] - hw_floor_ma
                if span_i > 0:
                    out["drop_ratio"] = _r((ref["i_idle_med"] - i_b) / span_i, 3)
    return out


# =========================================================================
#  hardware floor
# =========================================================================
PERIOD_MAX_BINS = 64      # intervals up to 6.4 s (NB rf256 = 2.56 s)
_PER = array('H', bytes(2 * PERIOD_MAX_BINS)) if array is not None else \
    [0] * PERIOD_MAX_BINS


def idle_period(b, t0=None, t1=None, min_edges=4):
    """The period of the paging spikes in an idle
    window -- rising edges of the bin MAX over a threshold relative to the
    window (median max + half of the way to its 95th percentile, >= 5 mA),
    the MODE of the intervals, refined by the mean of the intervals within
    one bin of it (0.64 s from 100 ms bins = 6 / 7). No list: one 64-slot
    counter. Returns {"period_s", "edges", "thr_ma"} or None."""
    ks = _window(b, t0, t1)
    n = len(ks)
    if n < 10:
        return None
    xx = b._max

    def mx():
        for k in ks:
            yield xx[k]
    med = _kth(mx, n // 2)
    p95 = _kth(mx, min(n - 1, int(n * 0.95)))
    thr = med + max(50, (p95 - med) // 2)          # 0.1 mA units
    h = _PER
    for i in range(PERIOD_MAX_BINS):
        h[i] = 0
    edges, prev, up = 0, None, False
    for k in ks:
        hi = xx[k] > thr
        if hi and not up:
            edges += 1
            if prev is not None and 0 < k - prev < PERIOD_MAX_BINS:
                h[k - prev] += 1
            prev = k
        up = hi
    if edges < min_edges:
        return None
    m = 1
    for i in range(1, PERIOD_MAX_BINS):
        if h[i] > h[m]:
            m = i
    if not h[m]:
        return None
    num = den = 0
    for i in (m - 1, m, m + 1):
        if 0 < i < PERIOD_MAX_BINS:
            num += i * h[i]
            den += h[i]
    return {"period_s": _r(num / den * b.dt()), "edges": edges,
            "thr_ma": _r(thr / 10.0, 1)}


def bins_median(b):
    """The median of the bin means (mA) of all of b, or None."""
    n = len(b)
    if not n:
        return None
    mm = b._mean

    def vals():
        for k in range(n):
            yield mm[k]
    return _r(_median_f(vals, n, 100.0))


def floor_stats(b, skip_s=2.0):
    """Median and sigma of a calibration watch (module off): the board's
    floor. The first skip_s are the switch-off transient."""
    ks = _window(b, skip_s, None)
    n = len(ks)
    if not n:
        return {}
    mm = b._mean

    def vals():
        for k in ks:
            yield mm[k]
    sig, _s = _sigma_f(vals, n, 100.0)
    return {"hw_floor_ma": _r(_median_f(vals, n, 100.0)),
            "sigma_ma": _r(sig, 3), "n": n}


# =========================================================================
#  SELFTEST for the REPL on the Pico: import sleepdet; sleepdet.selftest()
# =========================================================================
def _fragment(block=1024, cap=FRAG_CAP, alloc=bytearray):
    """Fill the heap with `block`-byte pieces until MemoryError, then free
    every other one: no free piece larger than ~2 x block is left (the
    first analysis wanted 16 kB in ONE piece). Returns (keep, filled): drop
    keep to undo. filled == cap means the heap was not full (a PC)."""
    keep = [None] * cap
    i = 0
    try:
        while i < cap:
            keep[i] = alloc(block)
            i += 1
    except MemoryError:
        pass
    for j in range(0, i, 2):
        keep[j] = None
    return keep, i


def selftest(n=4000, frag=True, out=print, block=1024):
    """A synthetic PSM watch of n bins (idle + paging spikes, the entry at
    30 %, the floor after) analysed on a heap cut into `block`-byte holes
    (_fragment) -- the old 16 kB failure as a test: the analysis must live
    without any large block. GC stays ON (the loops make short-lived
    floats; with gc off they alone would fill the heap). Prints
    gc.mem_free() before / after, what the analysis kept and the largest
    buffer of this module. Run after Ctrl+C in the REPL. Returns a dict."""
    import gc
    import time

    def free():
        try:
            return gc.mem_free()
        except AttributeError:                # CPython
            return -1

    def ms():
        try:
            return time.ticks_ms()
        except AttributeError:                # CPython
            return int(time.time() * 1000)
    gc.collect()
    f_start = free()
    b = Bins(BIN_MS, n)
    entry = int(n * 0.3)
    for k in range(n):
        v = 47.9 if k < entry else 17.3
        b._put(v, v + (75.0 if (k < entry and k % 13 == 0) else 0.3))
    plan = {"t_rel_s": n * 0.01, "t3324_s": n * 0.02}
    keep, filled = (None, 0)
    if frag:
        keep, filled = _fragment(block)
    gc.collect()
    f0 = free()
    t0 = ms()
    try:
        f = analyze(b, plan, hw_floor_ma=17.3, v_bus=5.0)
        verdict = f["verdict"]
    except MemoryError:
        f = None
        verdict = "MemoryError"
    dt = time.ticks_diff(ms(), t0) if hasattr(time, "ticks_diff") \
        else ms() - t0
    gc.collect()
    f1 = free()
    keep = None
    b.release()                    # the pool back
    gc.collect()
    full = bool(frag) and 0 < filled < FRAG_CAP
    r = {"n": n, "verdict": verdict, "ok": f is not None,
         "free_start": f_start, "free_before": f0, "free_after": f1,
         "kept_b": (f0 - f1) if f0 >= 0 else None,
         "block_b": block if full else None, "blocks": filled,
         "heap_full": full, "largest_buf_b": LARGEST_BUF_B[0],
         "bins_buf_b": 4 * n, "t_ms": dt}
    out("sleepdet.selftest(n=%d): verdict %s; heap %s; free %s -> %s B "
        "(analysis kept %s B), largest buffer here %d B, bins %d B "
        "(allocated once), %d ms -- %s"
        % (n, verdict, ("cut into %d B holes (%d blocks, no free piece "
                        "over ~%d B)" % (block, filled, 2 * block))
           if full else "not cut (frag off or not a Pico)", f0, f1,
           r["kept_b"], r["largest_buf_b"], r["bins_buf_b"], dt,
           "OK" if r["ok"] else "FAILED"))
    return r
