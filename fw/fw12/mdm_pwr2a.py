# mdm_pwr2a.py -- class Power2A(Power): the modem power of board 2A.
# Role: hands the Power class of THIS board to the rest of the modem chain.
#   Board 2A has no PWRKEY on the Mini PCIe card (pin 1 = WAKE#): the
#   modem branch (MDM_PWR_EN, TPS22975) and PERST# (MPCIe HD V1.0 3.7.3:
#   low 2-3.8 s resets) replace the pulses. Start: the branch goes on with
#   the UART (board.uart), RDY / APP RDY within MDM_BOOT_MAX_S, AT, CPSMS=0
#   read back, init() and the three AT+QCFG of the card (B5, written only
#   when different: NVM). Revive ladder: Esc + AT -> UART again -> PERST#
#   2.5 s -> the branch off >= 1 s and on. Wake from PSM (PSM_WAKE_2A):
#   "powercycle" only in 12.1. No pulse budget, no PWRKEY wake proof, no
#   deafness from the current (dev kit only).
# Does not: drive pins itself (board), register, measure, touch flash.
# Public: class Power2A; Power (= Power2A on board 2A, mdm_power.Power on
#   the dev kit -- the SAME class object there, nothing changes).
# Called by: mdm_reg (class Reg(Power)).
import time

import board
import config as cfg
import util
from mdm_power import RESET_ANSWER_S
from mdm_power import Power as _PowerKit

PERST_MS = 2500                # MPCIe HD 3.7.3: 2-3.8 s low
BRANCH_OFF_MS = 1000           # B5: the branch off at least 1 s
BOOT_MAX_S = 30                # RDY after the branch on (MDM_BOOT_MAX_S);
                               # the MPCIe HD gives no start time
# the card's settings read at start, written only when different (QCFG
# manual V2.0 3.1.2.3 / 3.1.2.4 / 3.1.2.6; saved in NVM by the module)
QCFG_2A = (("risignaltype", '"physical"'),
           ("urc/ri/other", '"pulse",120,1'),
           ("ledmode", "1"))


class Power2A(_PowerKit):
    # ---------- no PWRKEY: the pulses are the branch and PERST# ----------
    def can_wake_psm(self):
        """The branch off / on wakes the module from any state."""
        return True

    def _pulse_ok(self, kind):
        return True                    # no pulse budget on board 2A

    def pulse_wait_s(self):
        return 0

    def pulses_exhausted(self):
        return False

    def pwrkey_pulse(self, ms=None):
        return False                   # no PWRKEY on the card

    def reset_pulse(self, ms=None):
        """PERST# instead of RESET_N (module_reboot, reset_wake)."""
        return self._perst()

    def qsclk_on(self):
        """Not on board 2A in 12.1 (DTR stays low, sleep + eDRX is 12.3)."""
        self.log("  QSCLK: not used on board 2A in 12.1")
        return False

    def _perst(self, ms=PERST_MS):
        """PERST# low for ms (GP7 high), then released. Returns the
        measured width in ms."""
        self.expect_rdy()
        self.log("  PERST#: %d ms" % ms)
        t0 = time.ticks_ms()
        board.perst(True)
        try:
            self._sleep(ms / 1000.0)
        finally:
            board.perst(False)
        return time.ticks_diff(time.ticks_ms(), t0)

    def _boot_max_s(self):
        return getattr(cfg, "MDM_BOOT_MAX_S", BOOT_MAX_S)

    def _cpsms_off(self):
        """A module that slept comes up with CPSMS from its NVM: CPSMS=0 at
        once and read back (B5). True = read 0."""
        self.at("AT+CPSMS=0", expect=None)
        return self.psm_mode() == 0

    def _came_up(self, t_on, init=True):
        """After the branch went on at t_on: RDY within MDM_BOOT_MAX_S, AT,
        CPSMS=0, init(). -> {"ok", "rdy", "t_rdy_ms", "t_answer_s"[,
        "cpsms0"]}."""
        lim = self._boot_max_s()
        left = lim - time.ticks_diff(time.ticks_ms(), t_on) / 1000.0
        out = {"ok": False, "rdy": self._listen(max(0.0, left), "RDY")[0]}
        out["t_rdy_ms"] = time.ticks_diff(time.ticks_ms(), t_on)
        if self._await_at(t_on, lim + 5):
            out["ok"] = True
            out["t_answer_s"] = round(
                time.ticks_diff(time.ticks_ms(), t_on) / 1000.0, 1)
            out["cpsms0"] = self._cpsms_off()
            if init:
                self.init(pulse=False)
        return out

    def _cycle(self, why, init=True):
        """The branch off >= BRANCH_OFF_MS (board: GP0 / GP3 / GP8 inputs
        first), on, the UART again, then _came_up()."""
        self.log("  2A: modem branch off %d ms, on (%s)"
                 % (BRANCH_OFF_MS, why))
        self.expect_rdy(self._boot_max_s() + 30)
        board.power_modem(False)
        self.radio_is_on = None
        self._edrx_off_ok = False
        self._sleep(BRANCH_OFF_MS / 1000.0)
        board.power_modem(True)
        try:
            self.uart.deinit()
        except Exception:
            pass
        self._uart_open()
        return self._came_up(board.modem_on_at(), init)

    # ---------- start (B4 steps 5-6) ----------
    def _qcfg_2a(self):
        """Read the three QCFG of the card; write only a different one.
        -> {name: "ok" / "set" / "fail"}."""
        out = {}
        for name, want in QCFG_2A:
            v = self.payload(self.at('AT+QCFG="%s"' % name, wait=0.5),
                             "+QCFG:")
            got = v.split(",", 1)[1].replace(" ", "") if v and "," in v \
                else None
            if name == "ledmode" and got:
                got = got.split(",")[0]
            if got == want:
                out[name] = "ok"
                continue
            r = self.at('AT+QCFG="%s",%s' % (name, want), wait=0.5)
            out[name] = "set" if r is not None else "fail"
            self.log("  QCFG %s: %s -> %s (%s)" % (name, got, want,
                                                   out[name]))
        return out

    def boot_up(self, first=True):
        """B4 steps 5-6: the branch is on since board.uart(); RDY, AT,
        CPSMS=0, init(), the QCFG of the card. No answer -> the ladder
        (PERST#, the branch off / on). Returns the keys of Power.boot_up
        + "boot_seq" (board.boot_seq() with the times of steps 5-6, VBUS of
        the branch, RI)."""
        util.crumb("boot_up")
        seq = board.boot_seq() or {"board": board.BOARD}
        out = {"ok": False, "esc_ok": False, "reset_n": False,
               "boot_seq": seq}
        if seq.get("err"):
            out["stop"] = seq["err"]
            self.log("Start: board error %s -- the modem stays off"
                     % seq["err"])
            return out
        t_on = board.modem_on_at()
        if t_on is None:                   # the branch is off: switch on
            board.power_modem(True)
            self._uart_open()
            t_on = board.modem_on_at()
        u = self._came_up(t_on)
        seq["t_rdy_ms"] = u["t_rdy_ms"]
        seq["rdy"] = u["rdy"]
        if not u["ok"]:
            self.log("Start: no AT answer %d s after the branch on -> "
                     "ladder" % self._boot_max_s())
            rv = self.revive("start")
            u["ok"] = rv.get("ok", False)
            out["reset_n"] = rv.get("level", -1) >= 2
            if not u["ok"]:
                seq["err"] = "rdy"
                return out
            u["cpsms0"] = self._cpsms_off()
        seq["t_at_ms"] = time.ticks_diff(time.ticks_ms(), t_on)
        seq["vbus_v"] = board.meter_vbus()
        seq["ri"] = board.ri()
        seq["cpsms0"] = u.get("cpsms0")
        seq["qcfg"] = self._qcfg_2a()
        out["ok"] = True
        board.blink(3)                     # B7: the modem started
        self.log("Start: modem up on board 2A in %d ms (RDY %s)"
                 % (seq["t_at_ms"], u["rdy"]))
        return out

    # ---------- the revive ladder ----------
    def _revive(self, why, sample):
        t0 = time.ticks_ms()
        out = {"why": why, "ok": False, "level": -1, "saw_rdy": False}
        self.log("REVIVE (%s): level 0 -- Esc, AT" % why)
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
        if not cfg.REVIVE_ENABLED:
            out["stop"] = "disabled"
            return self._revive_done(out, t0)
        out["was"], by = self._was(out)    # the URC only on board 2A
        if by:
            out["was_by"] = by
        self.log("REVIVE: level 2 -- PERST# %d ms" % PERST_MS)
        out["reset_ms"] = self._perst()
        out["reset_valid"] = True
        t_p = time.ticks_ms()
        out["saw_rdy"] = self._listen(15, "RDY")[0]
        if self._await_at(t_p, RESET_ANSWER_S):
            out["ok"], out["level"] = True, 2
            out["cops_kind"] = self._cops_kind_wait(15)
            out["cpsms_mode_after"] = self.psm_mode()
            self.init(pulse=False)
        else:
            self.log("REVIVE: level 3 -- modem branch off / on")
            t_p = time.ticks_ms()
            u = self._cycle("revive " + why)
            out["saw_rdy"] = u["rdy"]
            out["cycle"] = True
            if u["ok"]:
                out["ok"], out["level"] = True, 3
                out["cops_kind"] = self._cops_kind_wait(15)
                out["cpsms_mode_after"] = 0 if u.get("cpsms0") else \
                    self.psm_mode()
        if out["ok"]:
            out["t_answer_s"] = round(
                time.ticks_diff(time.ticks_ms(), t_p) / 1000.0, 1)
        return self._revive_done(out, t0)

    # ---------- PSM wake, power on after QPOWD ----------
    def psm_wake(self, init=True):
        """PSM_WAKE_2A "powercycle" (12.1: the only one; "t3412" / "perst"
        come in 12.3): the branch off / on works from any state, also
        from PSM (rozbor 10. 11. kap. 5.3). A new attach follows. CPSMS=0
        read back right after RDY. init=False (ACT_LOW): no init() after.
        Returns the keys of Power.psm_wake + "how"."""
        util.crumb("b_sleep", 4)
        how = getattr(cfg, "PSM_WAKE_2A", "powercycle")
        if how != "powercycle":
            self.log("  PSM wake: %s not in 12.1 -> powercycle" % how)
        self.log("  PSM wake: modem branch off / on")
        t_p = time.ticks_ms()
        self.wake_at = t_p
        u = self._cycle("psm_wake", init=init)
        out = {"ok": u["ok"], "how": "powercycle", "rdy": u["rdy"],
               "pulse_ms": None}
        if u["ok"]:
            out["t_wake_answer_s"] = round(
                time.ticks_diff(time.ticks_ms(), t_p) / 1000.0, 1)
            if init and getattr(self, "_ca", None):
                self.tls_setup(self._ca)
        self.log("  PSM wake: ok=%s rdy=%s answer %s s"
                 % (out["ok"], out["rdy"], out.get("t_wake_answer_s")))
        return out

    def power_on(self):
        """After AT+QPOWD (the floor of the branch): the branch off / on.
        Returns {"ok", "rdy", "pulse_ms", "t_answer_s"}."""
        util.crumb("calib", 3)
        t_p = time.ticks_ms()
        u = self._cycle("power_on")
        out = {"ok": u["ok"], "rdy": u["rdy"], "pulse_ms": None}
        if u["ok"]:
            out["t_answer_s"] = round(
                time.ticks_diff(time.ticks_ms(), t_p) / 1000.0, 1)
        self.log("  power on: ok=%s rdy=%s" % (out["ok"], out["rdy"]))
        return out


Power = Power2A if board.MODEM_POWER == "switch" else _PowerKit
