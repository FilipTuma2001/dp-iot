# mdm_sel.py -- class Sel(Reg): network and RAT selection.
# Role: COPS mode and reading, the manual lock to (PLMN, RAT) and its
#   check, select_plmn() with data verification, enter_state() -- THE ONLY
#   place that switches network or technology -- unpin(), widest(), the
#   camped / registered PLMN, the APN.
# Does not: decide WHICH combo is next (rotation, plan).
# Public: class Sel.
# Called by: mdm_data (class Data(Sel)).
import time

import config as cfg
import util
from atparse import cops_fields, rat_from_tech
from mdm_reg import Reg


RAT_MODES = {"catm": 0, "nbiot": 1, "both": 2}      # AT+QCFG="iotopmode"
# <AcT> in +COPS: 8 = eMTC, 9 = NB-IoT (7 = E-UTRAN, some FW for Cat-M).
# <AcT> for AT+COPS=1,2,"<plmn>",<AcT> -- a manual lock carries the RAT.
RAT_ACT = {"catm": 8, "nbiot": 9}


class Sel(Reg):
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
        """Manual lock AT+COPS=1,2,"<plmn>",<AcT> (a lock carries the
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
        """Before every mode C point and in probe_restore: is the series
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
        registered (CEREG stat 1/5, or CGATT 1 when CEREG n=4 is
        blind -- else a false "unknown at the end" FINDING), numeric
        COPS?, and QNWINFO agrees."""
        if self.reg_state().get("stat") not in ("1", "5"):
            return None
        cops = self.cops_plmn()
        camp = self.camped_plmn()
        if cops and camp and cops != camp:
            self.log("  !! COPS says %s, QNWINFO %s -- label NOT filled"
                     % (cops, camp))
            return None
        if getattr(cfg, "LABEL_COPS_ONLY", True):
            return cops or None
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
            out.update(self.reg_reject())   # denied? with which cause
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
