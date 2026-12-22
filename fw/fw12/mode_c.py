# mode_c.py -- mode C: what the network allows (PSM and eDRX ranges).
# Role: one run of C on the slot's combo, class CRun(c_run.CBase): warm-up,
#   the TAU-min ladder, the TAU-max ladder (Active max rides on it),
#   Active 30 s, the range check, the eDRX edges, the ACT_LOW point
#   (c_points), then probe_restore and ONE batch: every point + one
#   range_summary.
# Does not: sleep (except the ACT_LOW point), send before probe_restore,
#   run a single point (c_run) or classify it (c_points), talk AT.
# Public: ranges_c(ctx, slot) -> {"ok", "summary", "plmn", "points",
#   "plmn_changed", "interrupted", "short_changed"}; CRun.
# Called by: mode_p.profile_p (C inside P), rotation.run_mode (C).
import time

import config as cfg
import store
from c_points import (ACT_MIN_CONFIRM, ACT_MIN_REQ, ACT_MIN_TAU_FILL_S,
                      GRANT_OK_SRC, PROBE_SWEEP_ACT_S, PSM_ACT_EDGE,
                      PSM_TAU_EDGE, TAU_MAX_CONFIRM, TAU_MAX_FALLBACK,
                      TAU_MAX_START, _put, _put_range, act_low_round,
                      classify_edge, psm_guard)
from c_run import CBase
from mode_b import PROBE_REG_TIMEOUT_S, PSM_REG_TIMEOUT_S, REQ_TAU_S
from report import base_msg, fail_msg, revive_msgs
from timers import (T3324_UNITS, T3412_UNITS, TAU_MAX_CEIL_S, dec_timer,
                    edrx_seconds, enc_exact, enc_timer, next_tau_above,
                    prev_tau_below, ptw_seconds, tau_encodable)
from util import log


TAU_FALLBACK_CEIL_S = 1116000  # highest value without the 320 h unit
# On WB-S1 codes 1101-1111 all mean 2621.44 s; 1101 is the unambiguous max.
EDRX_EDGE = {"nbiot": {"min": "0010", "max": "1111"},
             "catm": {"min": "0000", "max": "1101"}}
# confirmation codes one step inside the table
EDRX_CONFIRM = {"nbiot": {"min": "0011", "max": "1110"},
                "catm": {"min": "0001", "max": "1100"}}
PTW_EDGE = {"min": "0000", "max": "1111"}
PTW_CONFIRM = {"min": "0001", "max": "1110"}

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
# Warm-up point: the first cfun_cycle of a series was unreliable 4 times.
PROBE_WARMUP = True
PROBE_PSM_RATS = ("nbiot", "catm")
PROBE_EDRX_RATS = ("nbiot", "catm")

# Does act_short also end the eDRX phase? No: act_short is a finding about
# the network, not a firmware fault (psm_disable_failed still stops all).
PSM_ACT_SHORT_STOPS_EDRX = False


def ranges_c(ctx, slot):
    """Mode C on the current combo: what the network allows. IT NEVER
    SLEEPS (except the ACT_LOW point). Returns {"ok", "summary", "plmn",
    "points", "plmn_changed", "interrupted", "short_changed"}.

    Order: warm-up, TAU min ladder, TAU max ladder (Active max rides on
    it), Active 30 s (last PSM round, behind the gate), eDRX edges, ACT_LOW.
    Every point is kept in RAM and SENT only after probe_restore(), together
    with one range_summary -- the single source for the dashboard table.
    The series ends early on psm_disable_failed, act_short (PSM only) or
    plmn_drift; phases not run go out as skipped points.

    Every point runs on the SLOT's network, locked (after a watchdog reset
    "TMCZ Cat-M" once ran with COPS=0 and measured Vodafone). A PSM point
    the network did not confirm is not_granted; a point where the module
    slept is psm_entered, the series goes on."""
    modem = ctx["modem"]
    tgt = slot.get("plmn")
    if tgt and tgt in cfg.PLMN_RAT:
        modem.lock_target = (tgt, slot["rat"])
    try:
        return CRun(ctx, slot).run()
    finally:
        modem.lock_target = None


class CRun(CBase):
    """One run of mode C: the phases in their order (run), one method
    each; the state and the point machinery are in c_run.CBase."""

    # --- the run ------------------------------------------------------------
    def run(self):
        """The phases in their order, then finish()."""
        rat = self.rat
        if rat in PROBE_PSM_RATS and self.short:
            self.psm_short()
        if rat in PROBE_PSM_RATS:
            if PROBE_WARMUP and not self.short:
                self.warmup()
            self.tau_min()
            self.tau_max()
            self.act30()
            self.psm_check()
        if rat in PROBE_EDRX_RATS and rat in EDRX_EDGE:
            self.edrx_phase()
        # --- ACT_LOW: T3324 2 s, the LAST point, it SLEEPS ------------------
        low_fail = None
        if rat in PROBE_PSM_RATS and not self.short:
            low_fail = act_low_round(self)
        return self.finish(low_fail)

    # --- PSM phase ----------------------------------------------------------
    def psm_short(self):
        """One confirmation point instead of the warm-up and the ladders
        (the last profile had no PSM / eDRX); the rest of the phase sees
        "stopped" and asks nothing."""
        log("C: short series (D18) -- the last profile: no PSM, no eDRX")
        self.budget = 1
        r_s = self.psm_point("psm_tau", "min",
                             enc_timer(REQ_TAU_S, T3412_UNITS),
                             enc_timer(PROBE_SWEEP_ACT_S, T3324_UNITS))
        if r_s and r_s.get("granted_src") in GRANT_OK_SRC \
                and r_s.get("why") == "ok":
            self.short_changed = True
            log("C: !! PSM granted now -- the next P runs the full series")
        self.stop("c_short")

    def warmup(self):
        """The first cfun_cycle of a series was unreliable 4 times: one
        point that is discarded."""
        log("C: warm-up point (discarded)")
        store.arm("psm:%s:warmup" % self.rat)
        w = self.modem.probe_psm(enc_timer(REQ_TAU_S, T3412_UNITS),
                                 enc_timer(PROBE_SWEEP_ACT_S, T3324_UNITS),
                                 PSM_REG_TIMEOUT_S)
        store.disarm()
        self.n += 1
        ok_w, why_w = psm_guard(w)
        if not ok_w:
            self.stop(why_w)

    def tau_min(self):
        """TAU minimum (universal): 2 s -> L, then the value just below L
        decides WHAT L is:
          -> L again      L is the minimum (clamp), proven by granularity
          -> lower value  L is a DEFAULT: bisection finds the lowest request
                          that does NOT get L; the minimum is what THAT
                          request is granted (a clamp zone 3 h -> 4 h gives
                          4 h, not 3 h) and requests below it get the
                          default (tau_default_below_s)
          -> higher value no zone model fits -> variable
        Model (pitfall 107): out-of-range requests below the minimum get the
        default, in range the grant never falls as the request rises."""
        psm = self.psm
        self.budget = BUDGET_TAU_MIN
        tau_b = PSM_TAU_EDGE["min"]
        req = dec_timer(tau_b, T3412_UNITS)
        was = self.stopped
        if was:
            self.skip("psm_tau", "min", tau_b, req)
        ok, x = self.ask_min(tau_b)
        c = {"mode": "skipped" if was else "unknown"}
        if ok and x is None:
            c = {"mode": "rejected"}
        elif ok and x <= req:
            c = {"s": x, "mode": "any" if x == req else "variable",
                 "bound": "eq", "verified": x == req}
        elif ok:
            c = {"s": x, "mode": "clamp", "bound": "eq", "verified": False}
            below = prev_tau_below(x)
            ok_d, g_d = self.ask_min(below[1]) if below else (False, None)
            if ok_d and g_d == x:
                c["verified"] = True
            elif ok_d and g_d is not None and g_d < x:
                c = self.min_search(x, below, g_d)
            elif ok_d:
                c["mode"] = "variable"
        _put(psm, "tau_min", c)
        if c.get("default_s") is not None:
            psm["tau_default_s"] = c["default_s"]
            psm["tau_default_below_s"] = c["default_below_s"]
            del psm["tau_min_default_s"]
        log("C: TAU min: %s" % (c,))

    def ask_min(self, tau_b):
        """One point of the TAU-min ladder (Active = the sweep value)."""
        act_b = enc_timer(PROBE_SWEEP_ACT_S, T3324_UNITS)
        ok, g = self.answer(self.psm_point("psm_tau", "min", tau_b, act_b),
                            "granted_tau_s")
        if ok and g is not None:
            self.lad["min"].append((dec_timer(tau_b, T3412_UNITS), g))
        return ok, g

    def min_search(self, dflt, top, g_top):
        """The default zone ends in (2 s, top]: find the lowest encodable
        request whose grant is NOT the default dflt."""
        enc = tau_encodable(top[0])
        vals = [v for v, _b in enc]
        bits = dict(enc)
        grant = {len(vals) - 1: g_top}
        lo, hi, fits = 0, len(vals) - 1, True
        while hi - lo > 1:
            mid = (lo + hi) // 2
            ok_m, g_m = self.ask_min(bits[vals[mid]])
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

    def tau_max(self):
        """TAU maximum: 27 d -> 40 d, or X -> X exactly + next above X. An
        answer BELOW a granted value is a default above the range, not the
        maximum -- the search then walks up to it. Active max (11 160 s) is
        requested at every point of this ladder."""
        gt, psm = self.gt, self.psm
        self.budget = BUDGET_TAU_MAX
        ceil_s = TAU_MAX_CEIL_S if gt["tau320"] else TAU_FALLBACK_CEIL_S
        start = TAU_MAX_START if gt["tau320"] else TAU_MAX_FALLBACK
        req = dec_timer(start, T3412_UNITS)
        acts = []
        a_req = dec_timer(PSM_ACT_EDGE["max"], T3324_UNITS)
        was = self.stopped
        if was:
            self.skip("psm_tau", "max", start, req)
        ok, x = self.ask_max(start, acts)
        c = {"mode": "skipped" if was else "unknown"}
        if ok and x is None:
            c = {"mode": "rejected"}
        elif ok and x == req:
            c = {"s": req, "mode": "any", "bound": "ge", "verified": True}
            if start == TAU_MAX_START:
                top = dec_timer(TAU_MAX_CONFIRM, T3412_UNITS)
                ok_b, g_b = self.ask_max(TAU_MAX_CONFIRM, acts)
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
            ok_c, g_c = self.ask_max(bx, acts) if bx else (False, None)
            nxt = next_tau_above(x, ceil_s)
            ok_d, g_d = self.ask_max(nxt[1], acts) if nxt else (False, None)
            if ok_c and g_c != x:
                c["mode"] = "variable"
            elif ok_c and ok_d and g_d == x:
                c["verified"] = True
            elif ok_d and g_d is not None and g_d > x:
                c = self.max_search(x, nxt, g_d, ceil_s, req, acts)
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

    def ask_max(self, tau_b, acts):
        """One point of the TAU-max ladder with Active max; a granted Active
        above the requested TAU goes to acts."""
        act_b = PSM_ACT_EDGE["max"]
        r = self.psm_point("psm_tau", "max", tau_b, act_b)
        ok, g = self.answer(r, "granted_tau_s")
        if ok and g is not None and r.get("granted_act_s") is not None \
                and g > dec_timer(act_b, T3324_UNITS):
            # an Active from a TAU below the request is the TAU's cap
            # (T3324 <= T3412), never the Active maximum; a not_granted
            # echo never gives one
            acts.append(r["granted_act_s"])
        if ok and g is not None:
            self.lad["max"].append((dec_timer(tau_b, T3412_UNITS), g))
        return ok, g

    def max_search(self, dflt, first, g_first, ceil_s, req, acts):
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
            ok_m, g_m = self.ask_max(bits[vals[mid]], acts)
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

    def act30(self):
        """Active 30 s: the LAST PSM round, behind the gate. A short Active
        is the answer here, not a reason to stop."""
        gt, psm = self.gt, self.psm
        if gt["act30"] and not getattr(cfg, "ACT30_ENABLED", True):
            log("C: Active 30 s round skipped (ACT30_ENABLED = False)")
        if gt["act30"] and getattr(cfg, "ACT30_ENABLED", True):
            self.budget = BUDGET_ACT
            tau_b = enc_timer(ACT_MIN_TAU_FILL_S, T3412_UNITS)
            req = dec_timer(ACT_MIN_REQ, T3324_UNITS)
            was = self.stopped
            if was:
                self.skip("psm_act", "min", ACT_MIN_REQ, req)
            ok, x = self.answer(self.psm_point(
                "psm_act", "min", tau_b, ACT_MIN_REQ,
                PSM_REG_TIMEOUT_ACT30_S, True), "granted_act_s")
            c = {"mode": "skipped" if was else "unknown"}
            if ok and x is None:
                c = {"mode": "rejected"}
            elif ok and x <= req:
                # below 30 s is never asked: "<= x"
                c = {"s": x, "mode": "any", "bound": "le", "verified": True}
            elif ok:
                c = {"s": x, "mode": "clamp", "bound": "eq", "verified": False}
                if x > dec_timer(ACT_MIN_CONFIRM, T3324_UNITS):
                    ok_b, g_b = self.answer(self.psm_point(
                        "psm_act", "min", tau_b, ACT_MIN_CONFIRM,
                        PSM_REG_TIMEOUT_ACT30_S, True), "granted_act_s")
                    if ok_b and g_b == x:
                        c["verified"] = True
                    elif ok_b:
                        c["mode"] = "variable"
            _put(psm, "act_min", c)
            log("C: Active min: %s" % (c,))

    def psm_check(self):
        """One range check over every TAU grant of the run: a grant that is
        not a known default must lie inside [min, max], else the zone model
        failed and that edge is not verified. Then the findings of the run:
        an exact grant above the ladder's maximum, Active capped by TAU,
        legacy T3412, a network that confirmed no point at all."""
        psm, conf = self.psm, self.conf
        dflt = (psm.get("tau_default_s"), psm.get("tau_max_default_s"))
        seen = [g for g in self.taus if g not in dflt]
        if seen and psm.get("tau_min_s") is not None \
                and min(seen) < psm["tau_min_s"]:
            psm.update({"tau_min_s": min(seen), "tau_min_mode": "variable",
                        "tau_min_bound": "le", "tau_min_verified": False})
        if seen and psm.get("tau_max_s") is not None \
                and psm.get("tau_max_bound") == "eq" \
                and max(seen) > psm["tau_max_s"]:
            psm.update({"tau_max_s": max(seen), "tau_max_mode": "variable",
                        "tau_max_bound": "ge", "tau_max_verified": False})
        # a variable edge as the range it had (VF CZ / Cat-M once gave
        # 2 s -> 1020 s and 960 s -> 1500 s: "17 min ?" said nothing)
        for edge in ("min", "max"):
            if psm.get("tau_%s_mode" % edge) == "variable":
                _put_range(psm, "tau_" + edge, self.lad[edge] or
                           [(None, g) for g in seen])
        # the lower bound of the maximum = the largest EXACT grant of the
        # whole run (TMCZ NB once: the ladder of the maximum stopped at
        # 5.8 d, the sweep of the minimum got 12.5 d exactly)
        ex = max(self.exact) if self.exact else None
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
        if self.capped:
            psm["act_cap_rule"] = "le_tau"    # a finding about the network
        if self.legacy:
            psm["tau_legacy"] = True          # legacy T3412 seen
        # the network confirmed no point at all -> it gives no PSM
        if conf["not_granted"] and not conf["nw_granted"] \
                and not conf["psm_entered"]:
            psm["why"] = "not_granted"
            psm["nw_granted"] = False
            log("C: PSM not granted by the network (+CEREG only echoes the "
                "request, pitfall 123)")
        elif conf["nw_granted"] or conf["psm_entered"]:
            psm["nw_granted"] = True

    # --- eDRX phase ---------------------------------------------------------
    def edrx_phase(self):
        """The min and max edge of the eDRX cycle and the PTW, a confirmation
        one code inside when an edge was moved; ends with CFUN=0 (radio back
        on in probe_restore)."""
        rat, edrx, short = self.rat, self.edrx, self.short
        if self.stopped and (PSM_ACT_SHORT_STOPS_EDRX
                             or self.why not in ("act_short", "c_short")):
            for edge in ("min", "max"):
                self.skip("edrx_cycle", edge, EDRX_EDGE[rat][edge],
                          edrx_seconds(EDRX_EDGE[rat][edge], rat))
                self.skip("edrx_ptw", edge, PTW_EDGE[edge],
                          ptw_seconds(PTW_EDGE[edge], rat))
            edrx["why"] = "skipped"
        else:
            self.stopped, self.budget = False, BUDGET_EDRX
            # the first point after PSM needs a registration without PSM
            self.flush = rat in PROBE_PSM_RATS
            res = {}
            if short:
                self.budget = 1                   # the min edge only
            for edge in ("min", "max"):
                e_b, p_b = EDRX_EDGE[rat][edge], PTW_EDGE[edge]
                e_s, p_s = edrx_seconds(e_b, rat), ptw_seconds(p_b, rat)
                if short and edge == "max":
                    self.skip("edrx_cycle", edge, e_b, e_s, "c_short")
                    self.skip("edrx_ptw", edge, p_b, p_s, "c_short")
                    continue
                if res.get("why") == "not_used" or self.stopped:
                    nu = "not_used" if res.get("why") == "not_used" else None
                    self.skip("edrx_cycle", edge, e_b, e_s, nu)
                    self.skip("edrx_ptw", edge, p_b, p_s, nu)
                    continue
                r = self.point("edrx", "edrx", edge, e_b, p_b,
                               PROBE_REG_TIMEOUT_S, False) or {}
                if r.get("why") == "not_used":
                    res["why"] = "not_used"     # the cell does not use eDRX
                    continue
                ok, ge = self.answer(r, "granted_edrx_s")
                gp = r.get("granted_ptw_s") if ok else None
                cyc, ptw = [(e_s, ge)], [(p_s, gp)]
                if ok and r.get("why") == "ok":
                    res["why"] = "ok"
                # confirmation one code inside when the edge was moved
                moved = (lambda g, q: g is not None and (
                    g > q + 0.01 if edge == "min" else g < q - 0.01))
                if ok and (moved(ge, e_s) or moved(gp, p_s)):
                    ce, cp = EDRX_CONFIRM[rat][edge], PTW_CONFIRM[edge]
                    r2 = self.point("edrx", "edrx", edge, ce, cp,
                                    PROBE_REG_TIMEOUT_S, False) or {}
                    ok2, ge2 = self.answer(r2, "granted_edrx_s")
                    cyc.append((edrx_seconds(ce, rat), ge2))
                    ptw.append((ptw_seconds(cp, rat),
                                r2.get("granted_ptw_s") if ok2 else None))
                if ok:
                    _put(edrx, "cycle_" + edge, classify_edge(cyc, edge))
                    _put(edrx, "ptw_" + edge, classify_edge(ptw, edge))
                elif r.get("why") and not res.get("why"):
                    res["why"] = r["why"]
            edrx["why"] = res.get("why") or "unknown"
            if self.stopped and self.why == "psm_disable_failed":
                edrx["why"] = "psm_disable_failed"
        # the eDRX phase ends with CFUN=0 (radio back on in probe_restore)
        self.modem.edrx_disable()
        self.modem.cfun_off()

    # --- only here is it safe to connect and send ---------------------------
    def finish(self, low_fail):
        """probe_restore, the range_summary, the batch of every message.
        low_fail = why ACT_LOW failed (no repeat of C then)."""
        modem, slot, rat = self.modem, self.slot, self.rat
        plmn0, msgs, psm, edrx = self.plmn0, self.msgs, self.psm, self.edrx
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
        if self.why in ("psm_disable_failed", "edrx_disable_failed"):
            msgs.append(fail_msg("C", slot, self.why))
        s = base_msg(slot, "range_summary")
        s["plmn"], s["rat"] = plmn0 or "unknown", rat
        if psm:
            s["psm"] = psm
        if edrx:
            s["edrx"] = edrx
        s["gates"] = self.gt
        conf = self.conf
        if conf["points"] or conf["not_granted"] or conf["unconfirmed"] \
                or conf["psm_entered"]:
            s["confirm"] = conf
        s["run"] = {"points": self.n,
                    "t_s": round(time.ticks_diff(time.ticks_ms(), self.t0)
                                 / 1000.0, 1)}
        if self.why:
            s["run"]["stopped"] = self.why
        # interrupted = repeated in the next slot of the combo (rotation)
        intr = None
        if self.why == "plmn_drift":
            intr = "plmn_drift"
        elif not ok_r:
            intr = "restore_failed"
        elif self.reg_to and not self.answered:
            intr = "reg_timeout"
        if low_fail:
            # ACT_LOW failed (it is off for the combo now): never a repeat
            s["run"]["act_low_fail"] = low_fail
            if intr:
                log("C: %s after a failed ACT_LOW -- no repeat of C (F4)"
                    % intr)
                s["run"]["not_repeated"] = intr
                intr = None
        if intr:
            s["run"]["interrupted"] = intr
        if self.e0 is not None:
            s["run"]["e_mj"] = round(self.meter.e_mj - self.e0, 1)
        if changed:
            s["plmn_changed"] = True
            s["plmn_after"] = plmn1
        msgs.append(s)
        msgs += revive_msgs(self.ctx, slot)
        modem.lock_target = None         # the restore is done, the lock ends
        sent = self.tx.send_batch(msgs, "C", plmn=plmn0)
        log("C: done (%s/%s), %d registrations, sent %d of %d messages%s%s"
            % (plmn0, rat, self.n, sent, len(msgs),
               "" if not self.why else " [stopped: %s]" % self.why,
               "" if not intr else " [interrupted: %s -> again in the next "
               "slot]" % intr))
        if self.short:
            s["run"]["short"] = True
        if self.short_changed:
            s["run"]["short_changed"] = True
        return {"ok": bool(psm or edrx), "summary": s, "plmn": plmn0,
                "points": self.n, "plmn_changed": changed,
                "interrupted": intr,
                "short_changed": bool(self.short_changed)}
