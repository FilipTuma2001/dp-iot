# c_run.py -- the state of one run of mode C and its point machinery.
# Role: class CBase -- the fields of the series (stopped, why, budget, the
#   counters, the confirmations, the results, the messages) and what every
#   phase uses: point() with one retry on reg_timeout and the pauses after
#   a cluster of them, the probe call (armed), the message(s) of a point,
#   psm_point() with the hard caps, answer(), the drift check, skip().
# Does not: decide the order of the phases or classify an edge (mode_c,
#   c_points), talk AT (modem.probe_*).
# Public: CBase; REG_RETRY_PAUSE_S, REG_BURST_PAUSE_S, REG_BURST_N,
#   C_REG_PAUSE_BUDGET_S (the P estimate), PSM_TIMER_WAIT_S.
# Called by: mode_c (class CRun(CBase)); c_points.act_low_round gets the
#   object; startup (C_REG_PAUSE_BUDGET_S).
import time

import store
from c_points import (ACT_FLOOR_S, GRANT_OK_SRC, _nap, gates, is_silent,
                      probe_msg, psm_guard)
from mdm_probe import PSM_TIMER_MIN_ACT_S
from mode_b import PSM_REG_TIMEOUT_S, PSM_RETRIES
from report import fail_msg
from timers import (T3324_UNITS, T3412_UNITS, TAU_MAX_CEIL_S, dec_timer,
                    edrx_seconds, ptw_seconds)
from util import log


# Modes C/P only (mode B stays a simple check by AT+QPSMS?): after
# registration LISTEN (no AT) for +QPSMTIMER, the third confirmation of the
# granted timers. The modem caps the wait at granted Active - 30 s and
# skips it below PSM_TIMER_MIN_ACT_S. The warm-up point does not wait.
PSM_TIMER_WAIT_S = 40
# A reg_timeout is retried after a pause, not at once (TMCZ NB once had 7
# of 23 in one cluster with CEREG 0 / QCSQ NOSERVICE / QENG SEARCH = the
# module had no service, not an answer to the value); after every
# REG_BURST_N-th reg_timeout of a run a longer pause before the next try.
REG_RETRY_PAUSE_S = 60
REG_BURST_PAUSE_S = 120
REG_BURST_N = 3
# what the pauses add to a run of C in the P estimate (one cluster of 3:
# 2 retries + 1 burst pause)
C_REG_PAUSE_BUDGET_S = 2 * REG_RETRY_PAUSE_S + REG_BURST_PAUSE_S

class CBase:
    """The state of one run of mode C and its point machinery. The fields
    are the state of the series (stopped, why, n, budget, ...), the
    confirmation counters `conf` (sent as range_summary.confirm), the
    results `psm` / `edrx` (range_summary.psm / .edrx) and the messages
    `msgs` (sent only after probe_restore)."""

    def __init__(self, ctx, slot):
        self.ctx, self.slot = ctx, slot
        self.modem, self.tx = ctx["modem"], ctx["tx"]
        self.meter = ctx.get("meter")
        self.rat = slot["rat"]
        modem = self.modem
        plmn0 = None
        if getattr(modem, "lock_target", None):
            # locked on the slot's network -> that IS the series network; a
            # drift makes every point plmn_drift (never counted to the slot)
            if modem.ensure_lock() != "drift":
                plmn0 = modem.lock_target[0]
        self.plmn0 = plmn0 or modem.registered_plmn() or slot["plmn"]
        self.t0 = time.ticks_ms()
        self.e0 = getattr(self.meter, "e_mj", None)
        self.gt = gates()
        self.msgs = []
        self.stopped = False    # the PSM phase (or the run) has ended
        self.why = None         # ... and why
        self.n = 0              # registrations of the run
        self.budget = 0         # points left in the running phase
        self.flush = False      # the next eDRX point registers without PSM
        self.taus = []          # every confirmed TAU grant (range check)
        self.answered = 0       # points the network answered
        self.reg_to = 0         # reg_timeout attempts of the run
        self.burst = False      # a longer pause before the next point
        self.exact = []         # TAU grants equal to the request
        self.capped = False     # an Active cut by the TAU was seen
        self.legacy = False     # a legacy T3412 (decihours) was seen
        # (request, grant) per TAU ladder -- a variable edge is written as
        # the range it really had, not "X ?"
        self.lad = {"min": [], "max": []}
        self.short_changed = False
        # how many answered PSM points the network confirmed
        self.conf = {"points": 0, "nw_match": 0, "timer_expected": 0,
                     "timer_seen": 0, "timer_match": 0, "nw_granted": 0,
                     "not_granted": 0, "unconfirmed": 0, "psm_entered": 0,
                     "silent": 0}
        self.psm, self.edrx = {}, {}
        self.short = bool(ctx.get("c_short"))
        if self.gt["level"] == "full" and not self.gt["tau320"]:
            # "full" was wanted, the evidence is missing: say so
            log("C: !! gates closed (%s) -- 12.9 d max, no Active 30 s"
                % self.gt.get("why"))
            self.msgs.append(fail_msg("C", slot, "edges_unsafe",
                                      {"gates": self.gt}))

    # --- helpers of every phase -----------------------------------------
    def stop(self, why):
        if not self.stopped:
            log("C: !! PSM phase ends (%s)" % why)
        self.stopped, self.why = True, why

    def drift_of(self, r):
        """Was the point measured on the network the label claims?"""
        plmn0 = self.plmn0
        p = (r or {}).get("plmn")
        if not p or not plmn0 or p == plmn0:
            return None
        log("C: !! FINDING: point ran on %s, series is %s" % (p, plmn0))
        return p

    def count_psm(self, r):
        """Keep every granted TAU (range check) and count the network's
        confirmations of an answered PSM point. A point the network did not
        confirm is counted apart and never enters a range. A quiet floor
        without a grant (psm_silent) is counted apart too and switches
        nothing to "granted"; only qpsms / urc values enter the ranges and
        the list of exact grants."""
        conf = self.conf
        if r.get("tau_legacy"):
            self.legacy = True             # decihours seen
        if is_silent(r):
            conf["silent"] += 1
            return
        if r.get("psm_entered"):
            conf["psm_entered"] += 1
        if r.get("why") == "not_granted":
            conf["not_granted"] += 1
            return
        if r.get("why") == "grant_unconfirmed":
            conf["unconfirmed"] += 1       # no answer, no range
            return
        if not r.get("reg_ok") or r.get("granted_tau_s") is None:
            return
        conf["nw_granted"] += 1 if r.get("nw_granted") else 0
        if r.get("granted_src") in GRANT_OK_SRC:
            self.taus.append(r["granted_tau_s"])
            if r.get("req_tau_s") == r["granted_tau_s"]:
                self.exact.append(r["granted_tau_s"])
        conf["points"] += 1
        conf["nw_match"] += 1 if r.get("nw_match") else 0
        ga = r.get("granted_act_s")
        if ga is not None and ga >= PSM_TIMER_MIN_ACT_S:
            conf["timer_expected"] += 1
        conf["timer_seen"] += 1 if r.get("timer_seen") else 0
        conf["timer_match"] += 1 if r.get("timer_match") else 0

    def skip(self, param, edge, bits, s, why=None):
        self.msgs.append(probe_msg(self.slot, self.plmn0, self.rat, param,
                                   edge, bits, s, None,
                                   why=why or self.why, skipped=True))

    def point(self, kind, param, edge, a_bits, b_bits, timeout_s,
              allow_short):
        """One point + one retry on reg_timeout (the timed-out attempt is
        sent too). Returns r, or None when not run / measured elsewhere."""
        if self.stopped or self.budget <= 0:
            return None
        self.budget -= 1
        r = None
        for _attempt in range(1 + PSM_RETRIES):
            if _attempt or self.burst:
                # never at once -- a cell search is not over in seconds;
                # after every 3rd reg_timeout a longer pause
                pz = REG_BURST_PAUSE_S if self.burst else REG_RETRY_PAUSE_S
                self.burst = False
                log("C:   pause %d s before the %s (reg_timeout %d in the "
                    "run)" % (pz, "retry" if _attempt else "next point",
                              self.reg_to))
                _nap(pz)
            r = self._probe(kind, a_bits, b_bits, timeout_s, allow_short)
            dr = self.drift_of(r)
            why = "plmn_drift" if dr else None
            k0 = len(self.msgs)
            r = self._point_msgs(kind, param, edge, a_bits, b_bits, r, why)
            if dr:
                # kept (it cost a registration) but out of classification
                for m in self.msgs[k0:]:
                    m["inconclusive"] = True
                    m["plmn_at_point"] = dr
                self.stop("plmn_drift")
                return None
            if r.get("why") == "reg_timeout":
                self.reg_to += 1           # a C without any answer
                if self.reg_to % REG_BURST_N == 0:
                    self.burst = True      # a longer pause next
            else:
                break
        if r.get("reg_ok"):
            self.answered += 1
        if kind == "psm":
            self.count_psm(r)
            ok, why = psm_guard(r, allow_short)
            if not ok:
                self.stop(why)
        elif r.get("why") == "psm_disable_failed":
            self.stop("psm_disable_failed")
        return r

    def _probe(self, kind, a_bits, b_bits, timeout_s, allow_short):
        """One registration with the requested values, armed (a reset in
        the middle is cleaned up at the next start). A PSM answer the
        network did not confirm becomes not_granted / grant_unconfirmed."""
        modem, rat = self.modem, self.rat
        if kind == "psm":
            store.arm("psm:%s:%s/%s" % (rat, a_bits, b_bits))
            r = modem.probe_psm(a_bits, b_bits, timeout_s,
                                timer_wait_s=PSM_TIMER_WAIT_S,
                                diag_pre=not allow_short)
        else:
            store.arm("edrx:%s:%s/%s" % (rat, a_bits, b_bits))
            r = modem.probe_edrx(a_bits, b_bits, rat, timeout_s,
                                 flush_psm=self.flush)
            self.flush = False
        store.disarm()
        self.n += 1
        if kind == "psm" and r.get("reg_ok") and r.get("why") == "ok":
            if r.get("nw_granted") is False and r.get("qpsms_ok") \
                    and not r.get("timer_seen"):
                # QPSMS? answered without network values and no
                # +QPSMTIMER -- +CEREG only echoed the request (123)
                r = dict(r)
                r["why"] = "not_granted"
            elif r.get("granted_src") == "unconfirmed":
                # QPSMS? did not answer -- neither granted nor refused;
                # unknown like reg_timeout
                r = dict(r)
                r["why"] = "grant_unconfirmed"
        return r

    def _point_msgs(self, kind, param, edge, a_bits, b_bits, r, why):
        """The message(s) of one attempt and its log line. Returns r: a
        quiet floor becomes psm_silent, an Active cut by the TAU is
        marked act_capped_by_tau."""
        slot, plmn0, rat, msgs = self.slot, self.plmn0, self.rat, self.msgs
        if kind == "psm":
            req_t = dec_timer(a_bits, T3412_UNITS)
            req_a = dec_timer(b_bits, T3324_UNITS)
            if is_silent(r) and r.get("why") != "psm_silent":
                # an old-shaped dict (psm_entered by the current,
                # nw_granted True) is a quiet floor, not a grant
                r = dict(r)
                r.update({"why": "psm_silent", "psm_silent": True,
                          "psm_entered": False, "nw_granted": False})
            ga_, gt_ = r.get("granted_act_s"), r.get("granted_tau_s")
            if ga_ is not None and gt_ is not None and req_a \
                    and ga_ <= gt_ and ga_ < req_a \
                    and r.get("granted_src") in GRANT_OK_SRC:
                # the network keeps T3324 <= T3412 (pitfall 145) -- an
                # Active cut by the TAU is not its maximum
                r = dict(r)
                r["act_capped_by_tau"] = True
                self.capped = True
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
        return r

    def psm_point(self, param, edge, tau_b, act_b,
                  timeout_s=PSM_REG_TIMEOUT_S, allow_short=False):
        """PSM point with the HARD CAPS enforced at the call."""
        tau_s = dec_timer(tau_b, T3412_UNITS) or 0
        act_s = dec_timer(act_b, T3324_UNITS) or 0
        if tau_s > TAU_MAX_CEIL_S or act_s < ACT_FLOOR_S:
            log("C: !! %s/%s is outside the hard caps -- not sent"
                % (tau_b, act_b))
            return None
        return self.point("psm", param, edge, tau_b, act_b, timeout_s,
                          allow_short)

    def answer(self, r, key):
        """(answered, granted): answered False = no network answer;
        not_granted = answered, nothing granted."""
        if not r or not r.get("reg_ok"):
            return False, None
        if r.get("why") in ("grant_unconfirmed", "act_low_blind") \
                or is_silent(r):
            return False, None             # no answer of the network
        if r.get("why") == "not_granted":
            return True, None
        g = r.get(key)
        if g is not None and key in ("granted_tau_s", "granted_act_s") \
                and r.get("granted_src") not in GRANT_OK_SRC:
            return False, None             # a PSM value nobody confirmed
        return True, g
