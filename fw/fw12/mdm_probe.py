# mdm_probe.py -- class Probe(Psm): the probe points of mode C (and B).
# Role: probe_psm() -- one PSM point in a SAFE order (request, CFUN,
#   registration, read the grant, radio off) with a module that falls
#   asleep woken and the point closed; probe_edrx(); probe_restore() --
#   the radio back on without PSM / eDRX before anything is sent.
# Does not: decide the values or classify them (c_points, mode_c).
# Public: class Probe; PSM_TIMER_MIN_ACT_S.
# Called by: mdm_gnss (class Gnss(Probe)); c_run (PSM_TIMER_MIN_ACT_S).
import time

import util
from atparse import psm_why
from mdm_psm import Psm
from timers import T3324_UNITS, T3412_UNITS, dec_timer, enc_timer


# Codes where the Quectel eDRX AN and 3GPP disagree (flag them, pitfall 88).
EDRX_AMBIG = {"catm": ("1110", "1111"),
              "nbiot": ("0000", "0001", "0100", "0110", "0111", "1000")}

# +QPSMTIMER is reported when T3324 starts, i.e. at RRC release (QCFG manual
# 3.1.1.9). Waiting for it is allowed only when the GRANTED Active Time is
# at least this long: after the URC the rest of the window is >= 30 s.
PSM_TIMER_MIN_ACT_S = 60
STEP6_B = 400                  # the trace of step 6/6 kept per point


class Probe(Psm):
    # ---------- mode B/C: one PSM probe point ----------
    def _current_mean(self, seconds=1.0):
        """Mean current in mA over `seconds` (tick() runs), None without
        sampling. The reference of a PSM point."""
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
        >= 30 s after it (PSM_TIMER_MIN_ACT_S). granted_src = "qpsms" |
        "urc" (+QPSMTIMER) | "cereg_only"; cereg_only is NOT a grant
        (nw_granted False) -- +CEREG echoes the request on 23001/catm where
        the network gives no PSM (pitfall 123).

        The series network is locked before the request (lock_target). A
        module that SLEEPS inside the point (PSM POWER DOWN, or a quiet
        current >= PSM_DROP_MA below the point's reference) is woken by
        PWRKEY, CPSMS=0 is verified, and the point is "psm_entered" -- a
        result, the series goes on.

        Without a registration the point carries "diag": CEREG?, CFUN? and
        COPS? BEFORE the radio goes off (only with diag_pre -- never in the
        short Active-30 window), the EMM cause, T3402 and CEER after.

        Step 1/6 sends no CEDRXS=0 into a radio that is OFF when eDRX is
        provably off since step 6/6 of the previous point (2x ERROR +
        CFUN=1, ~3 s per point, pitfall 80).
        keep_if_granted (mode B): a point the network GRANTED returns after
        step 5 with out["open"] = True -- PSM armed, radio on, the module
        may sleep; the caller watches, wakes and closes it.
        keep_if_granted = "act_low": also a grant QPSMS? did not confirm
        ("unconfirmed" -- +QPSMTIMER or the sleep decides while watching);
        only a REFUSED grant (cereg_only) is closed at once."""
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
        # the series network, locked BEFORE anything is requested
        lk = self.ensure_lock()
        if lk == "drift":
            cur = self.cops_read()[1]
            self.log("  PSM: the module is on %s, not on the series network "
                     "-- point not measured (plmn_drift)" % cur)
            return {"reg_ok": False, "disable_ok": True, "why": "plmn_drift",
                    "plmn": cur, "lock": lk}
        # the point's reference current (awake, radio on)
        self._i_point_ma = self._current_mean(1.0)
        util.crumb("psm_point", 2)
        self.log("  PSM step 2/6: CPSMS=1 TAU=%s ACT=%s" % (tau_bits, act_bits))
        self.psm_request_bits(tau_bits, act_bits)
        util.crumb("psm_point", 3)
        self.log("  PSM step 3/6: cfun_cycle (registration applies the request)")
        # this point's URCs only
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
            # silent even to CFUN? -- waiting for +CEREG only delays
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
        self._psm_granted(out, det, timer_wait_s, diag_pre)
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

    def _psm_granted(self, out, det, timer_wait_s, diag_pre):
        """Step 5/6: what was granted -- the bits of the +CEREG that said
        "registered", else read; confirmed (QPSMS?); +QPSMTIMER awaited when
        the granted Active leaves >= 30 s. No registration: the granted
        values anyway + the diagnostics while the radio is on."""
        t_reg, how = det["t"], det["how"]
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
                out["diag"] = self.reg_diag_pre()   # the radio is still on

    def psm_point_close(self, out, t_on=None, pre_why=None):
        """Step 6/6 of a PSM point: CPSMS=0 verified, eDRX off, the camped
        cell, radio OFF; why and granted_src. Also closes an open point of
        mode B that did not sleep. Every command of the
        step with its answer time and a short answer, then one AT+CFUN? ->
        out["diag"]["step6"] -- the "quiet floor" seen twice on TMCZ
        Cat-M (CFUN=0 and a late answer?). Behaviour unchanged."""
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
                # deaf, not asleep: the stop stays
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
            # quiet on the floor, but nothing of
            # the NETWORK says PSM (no QPSMS? values, no +QPSMTIMER, no
            # PSM POWER DOWN) -- seen on TMCZ Cat-M. PSM, a silent PSM or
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
        """Did the module SLEEP in this point? "urc" (PSM POWER DOWN
        after AT+CFUN=1), the revive's verdict ("current"), or None."""
        d = self.psm_down_at
        if d is not None and t_on is not None and time.ticks_diff(d, t_on) >= 0:
            return "urc"
        rv = self.last_revive or {}
        if rv.get("was") == "psm":
            return rv.get("was_by") or "current"
        return None

    def _psm_entered(self, out, by, t_on):
        """The point is a result -- PSM was granted AND entered. Granted
        values from the URCs of the point when the reads missed them."""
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
        """WHO confirms the granted PSM. qpsms = the network values of
        AT+QPSMS?, urc = +QPSMTIMER, cereg_only = QPSMS? ANSWERED without
        network values and no +QPSMTIMER (the +CEREG bits alone echo the
        request, pitfall 123) = NOT granted; unconfirmed = QPSMS? gave no
        answer at all -- neither granted nor refused, nw_granted stays
        unset (a lost read must not claim "the network gives no PSM").
        a sleep proves a grant only with the URC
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
        present = granted_src "qpsms"."""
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

    def probe_edrx(self, edrx_bits, ptw_bits, rat="nbiot", timeout_s=180,
                   flush_psm=False):
        """One eDRX probe point. Returns {reg_ok, req_cmd, granted_edrx_s,
        granted_ptw_s, why, ...}.

        flush_psm=True: a registration with PSM cancelled BEFORE the eDRX
        request (the network grants PSM XOR eDRX, pitfall 65). Registration
        is detected from the URC (pitfall 78). The series network is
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
            # PSM is off here, no window to sleep -- read it all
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
        off after step 6/6 and it would always fail (pitfall 80). The
        lock of the series is checked once registered."""
        util.crumb("restore")
        if not self.at_ready(tries=2):
            self.revive("restore")          # deaf before restoring
        if not self.psm_disable():
            self.log("  probe_restore: disable not applied -> CFUN cycle and "
                     "second try")
            self.cfun_cycle(tls=False)
            self.psm_disable()
        if not self.cfun_cycle():
            self.revive("cfun")             # the radio did not come on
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
            self.last_restore_diag = d      # goes out as mode_fail
            self.log("  probe_restore: diag %s" % (d,))
        return ok
