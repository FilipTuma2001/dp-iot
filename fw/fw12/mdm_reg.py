# mdm_reg.py -- class Reg(Power): registration, PDP, time, signal.
# Role: the registration detected from the +CEREG URC (a query is the
#   fallback), its time and flags, the diagnostics of a failed one (CEREG?,
#   QENG, QCSQ, EMM cause, CEER), PDP activation and data counters, the RTC
#   from NITZ (AT+QLTS), net_info() and QCSQ, the RAT configuration, the
#   Rel-12 PSM version in NVM.
# Does not: choose the network (mdm_sel), negotiate PSM (mdm_psm).
# Public: class Reg.
# Called by: mdm_sel (class Sel(Reg)).
import time
from machine import RTC

import config as cfg

from at import URC_TAIL_B
from atparse import (cereg_cause, cereg_fields, cereg_reject, cereg_stat,
                     cereg_timers, rat_from_tech, valid_rsrp, valid_rsrq)
from mdm_pwr2a import Power
from timers import t3412_ext_ok


# AT+QPSMCFG=<threshold>,<PSM_version>; bit 2 (4) = Rel-12 PSM with
# context retention (pitfall 74). Written once at init when different.
PSM_CFG_THRESHOLD_S = 20
PSM_VERSION_REL12 = 4
MODE_RAT = {0: "catm", 1: "nbiot", 2: "both"}
# one AT answer in the diagnostics of a failed registration
DIAG_TXT_B = 80
DIAG_QENG_B = 120              # one +QENG servingcell line is ~100 B
# with a legacy T3412 (decihours, VF Cat-M) the
# +CEREG of n=4 is blind -- the registration is then asked by AT+CGATT?
# this often (ACT_LOW: CFUN=1 -> PSM in ~10 s, the release at ~8 s)
BLIND_POLL_S = 0.5
BOOT_WAIT_S = 15               # APP RDY after a RDY seen in an answer
BOOT_TOKENS = ("RDY", "+CPIN:", "+QUSIM:", "+CFUN:", "SMS DONE")
QCSQ_TRIES_S = 1.0             # 1 s between the QCSQ tries


class Reg(Power):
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
        """Reads until the actual answer (no fixed sleep). Through
        reg_state() -- also when CEREG n=4 is blind."""
        return self.reg_state().get("stat") in ("1", "5")

    def reg_state(self):
        """Registration that does NOT depend on CEREG n=4 (
        pitfall 149). (1) AT+CEREG? as before; (2) no +CEREG: line in an
        answer (OK / ERROR / +CME ERROR only -- VF Cat-M with a legacy
        T3412) -> AT+CGATT? (AT manual 9.1: 1 = PS attached) and the PLMN
        from AT+COPS? (numeric, init) / QNWINFO. Returns {"stat", "how":
        "cereg" | "cgatt" | None[, "plmn", "blind", "resp"]}. A module that
        does not answer at all is silent, not blind."""
        r = self.at_long("AT+CEREG?", 5)
        f = cereg_fields(r)
        if f is None and r and self._booting(r):
            # the answer was the module's start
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
        """An answer that is the module's start-up URCs."""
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
        """How the registration of a point was seen and whether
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
        """A +CEREG with <stat> 1/5 seen by ANY read after AT+CFUN=1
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
                        URC or n=4 query (an older firmware took them only
                        from a URC caught here and asked again after the
                        wait)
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
                    # CEREG n=4 blind (legacy T3412), PS attach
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
        """Short network state for the log (+ CGATT)."""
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
        r = self.at("AT+CEREG?", wait=0.8)
        self.last_cereg_raw = r
        c = cereg_fields(r)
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
                # QNWINFO alone is a CAMPED cell (pitfall 76): only a
                # numeric COPS? equal to it labels the message
                strict = getattr(cfg, "LABEL_COPS_ONLY", True)
                if reg_ok and camp and (cops == camp or
                                        (cops is None and not strict)):
                    d["oper"] = camp
                elif camp:
                    d["camped_plmn"] = camp
                    if d.get("earfcn") is not None:
                        d["camped_earfcn"] = d["earfcn"]
                    if cops:
                        d["cops_plmn"] = cops
                    elif reg_ok:
                        d["label_why"] = "cops_none"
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
        values only ({} otherwise). tries > 1 asks again 1 s apart
        until the RSRP is valid (P on Cat-M read -44 dBm 3.3-3.8 s after
        its registration, 3 of 3 times on 23001/catm)."""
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

    # ---------- why did a registration not happen? ----------
    @staticmethod
    def _short(r, n=DIAG_TXT_B):
        """AT answer as one short line; an empty answer is recorded too."""
        r = (r or "").strip().replace("\r\n", " | ").replace("\r", "")
        return (r or "<none>")[:n]

    def reg_diag_pre(self):
        """While the radio is still on: CEREG? raw (an empty answer or a
        timeout is a finding, VF Cat-M), CFUN? and COPS?.
        the reject cause from the SAME CEREG? (n stays 4: AT
        manual 9.8, <cause_type>,<reject_cause> -- parsed only when there),
        AT+QENG="servingcell" raw (NOT in AT manual V2.0, seen on BG77 on
        on the desk: RRC state, PCI, EARFCN, TAC, RSRP/RSRQ/SINR in one line --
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
        # RRC state -- a module searching a cell (TMCZ NB once:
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
