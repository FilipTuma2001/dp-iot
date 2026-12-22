# mdm_psm.py -- class Psm(Data): CFUN, PSM, eDRX, RRC, inactivity.
# Role: CFUN with verification, PSM and eDRX requests, reading what was
#   granted (+CEREG bits, QPSMS?, +QPSMTIMER), disabling both with
#   verification, the RRC state and its release (+QCSCON), the inactivity
#   timer measured by ping.
# Does not: run a probe point (mdm_probe) or decide the requests.
# Public: class Psm.
# Called by: mdm_probe (class Probe(Psm)).
import time

import config as cfg
import util
from mdm_data import Data
from timers import (T3324_UNITS, T3412_UNITS, dec_timer, edrx_seconds,
                    psm_timer_of, ptw_seconds)


# AcT-type for AT+CEDRXS / AT+QPTWEDRXS: 4 = WB-S1 (Cat-M), 5 = NB-S1.
EDRX_ACT_TYPE = {"catm": 4, "nbiot": 5}
# AT+CFUN (AT manual 2.22): maximum response time 15 s. Waiting a fixed
# 5 s without a check was not enough: verified by AT+CFUN?.
CFUN_WAIT_S = 5
CFUN_MAX_S = 15


class Psm(Data):
    # ---------- PSM / eDRX ----------
    def cfun_state(self):
        """AT+CFUN? -> <fun> (0 / 1 / 4) or None (AT manual 2.22)."""
        v = self.payload(self.at_long("AT+CFUN?", 5), "+CFUN:")
        try:
            return int(v.split(",")[0])
        except Exception:
            return None

    def _cfun(self, fun):
        """AT+CFUN=<fun> VERIFIED by AT+CFUN?. The fixed 5 s wait of
        stays; a missing answer is awaited up to the 15 s of the AT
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
            self.radio_is_on = {1: True, 0: False}.get(got)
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
        """CFUN 0->1, each step verified. QMTCFG/QSSLCFG and URC
        settings are not persistent, both are restored. tls=False skips
        TLS (probe_psm: ~8 s of AT commands would fall into the window
        before PSM). Returns True when the radio is provably on."""
        self._cfun(0)
        self._sleep(3)
        # moment the radio goes ON -- registration time is measured from
        # AT+CFUN=1 (the answer comes as soon as it is there)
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
        self.qpsms_ok says whether +QPSMS: came at all (an answer with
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
        switch the radio off right after. allow_revived (probe_psm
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
            # the module went deaf HERE once. Revive it, then send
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
        self._edrx_off_ok = False          # a request is pending now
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
        """AT+CEDRXRDP must say AcT-type 0 = "not using eDRX" (AT
        manual 6.13). On the desk (BG95, NB-IoT): CEDRXS=0 also clears the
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
            self._edrx_off_ok = True       # provably off (CEDRXRDP)
            return True
        self._edrx_off_ok = False
        self._disable_why = "rdp_active"
        self.log("  !! eDRX still in use after CEDRXS=0 (CEDRXRDP) "
                 "-> radio off")
        self.cfun_off()
        return False

    def edrx_disable(self, verify=True):
        """Disable eDRX: the WRITE return code, then a READ of AT+CEDRXRDP
        . The third try is after AT+CFUN=1: CEDRXS=0 fails with the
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
