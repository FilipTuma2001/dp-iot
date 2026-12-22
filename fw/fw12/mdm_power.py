# mdm_power.py -- class Power(At): everything bound to the dev kit's power.
# Role: PWRKEY / RESET_N pulses (one pin inside the module) with GC off and
#   their budget per hour, revive() -- the ladder for a DEAF module (Esc +
#   AT, UART re-init, PWRKEY, RESET_N), init() and boot_up() at start,
#   module_reboot(), psm_wake(), power_down() / power_on() (AT+QPOWD, the
#   board floor), QSCLK and reset_wake() (eDRX sleep test).
# Does not: register or measure; touch the flash (pulse_save hook).
# Public: class Power; PSM_DROP_MA.
# Called by: mdm_pwr2a (class Power2A(Power), and it hands the class of
#   the board to mdm_reg); c_points (PSM_DROP_MA).
import time

import board
import config as cfg
import sleepdet
import util
from at import URC_TAIL_B, At
from atparse import cops_kind


# PWRKEY pulse windows (HW design V1.3): power-on 500-1000 ms (3.6.1),
# power-down 650-1500 ms (3.6.2.1), reset 2000-3800 ms (3.7). A width out
# of its window makes the result INVALID (pitfall 86).
PULSE_OK_MS = (500, 650)
RESET_OK_MS = (2000, 3800)
RESET_MAX_MS = 3800            # own hard cap; PWRKEY_MAX_MS stays 1500
# a PSM module draws >= this much less than awake (17.3 vs 47-56 mA
# on the dev kit, pitfall 121) -- a DIFFERENCE, not a level (pitfall 95);
# per sensor (sleepdet.SENSOR_MA: 10 on the dev kit)
PSM_DROP_MA = sleepdet.sensor_ma("psm_drop")
PSM_QUIET_S = 20               # current window inside a PSM point
EPOCH_VALID = util.EPOCH_VALID  # RTC below 2025-01-01 = not set
# after RDY the AT is tried AT ONCE, but for this long after the pulse
# (bench: the answer 11.3-11.5 s after a 550 ms wake from PSM, 16 s
# after RESET_N 2.5 s -- RDY comes earlier than the first answer)
WAKE_ANSWER_S = 20
RESET_ANSWER_S = 25


class Power(At):
    # ---------- PWRKEY / RESET_N (the same pin inside the module) ----------
    def _pulse(self, ms):
        """Drive PWRKEY low for `ms` with GC off; returns the MEASURED width
        in ms or None. A GC pause could stretch 550 ms past 650 ms and turn
        a wake-up into a power-down (pitfall 86). No tick() inside: the
        longest pulse (3.8 s) is far below the 8 s watchdog."""
        import gc
        self.expect_rdy()              # this boot is ours
        try:
            # pull=None is mandatory (pitfall 73)
            p = board.pwrkey_pin()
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
        # the budget of its KIND (>= 2 s low = RESET_N, HW design 3.7)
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

    # ---------- pulse budgets, separate per kind, across restart ------
    def can_wake_psm(self):
        """Can a module in PSM be woken here? The dev kit: PWRKEY wired
        (mode B leaves it asleep only then -- else it sleeps to its TAU)."""
        return bool(cfg.PWRKEY_ENABLED and cfg.PWRKEY_PIN is not None)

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
        limit. Only the last hour is ever saved."""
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
        """READ the UART only (no AT) for up to `seconds`. Ends right
        after `token` (until=True; an older firmware always waited all of
        it) and returns (seen, URC lines) -- +CEREG, +QPSMTIMER, PSM POWER
        DOWN, +QCSCON, RDY."""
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
        """AT right away and repeatedly until it answers or limit_s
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
        at_ready(5) | -1 nothing helped. Each pulse kind has its own
        budget; level 2 not allowed -> straight to level 3 when RESET_N
        is. After an answer at level 2/3, BEFORE init(): COPS? (cops_kind)
        and CPSMS? (still armed?). was = "psm" when PSM POWER DOWN is
        newer than the last answer of the module, or the current was quiet
        and >= PSM_DROP_MA below the reference; else "deaf" (cops_kind says
        "reboot" after a PSM wake on BG95M3LAR02A04).
        Never touches flash; callers report and persist.
        Returns a dict, also kept in self.last_revive and self.revive_log."""
        util.BB_FORCE[0] += 1          # revive lines go to the black box
        util.crumb("revive")
        try:
            return self._revive(why, sample or self.sample)
        finally:
            util.BB_FORCE[0] -= 1

    def _was(self, out):
        """PSM or a deaf module? Evidence independent of cops_kind.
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
        # a module stuck in '>' swallows AT and ignores 550 ms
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
        # inside a PSM point the quiet window is 20 s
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
        # proof of a module hung in '>')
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
        # after a (re)start nothing is known about the radio or eDRX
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
            # proof is the AT ANSWER, not the pulse; app writes flash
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
        """Start ladder: Esc -> AT -> 550 ms PWRKEY -> AT (init()),
        then RESET_N 2.5 s -> RDY -> AT. A hung but running module ignores
        550 ms (HW design 3.6: power-down needs 650-1500 ms); RESET_N 2-3.8 s
        resets it (3.7) -- 35 silent starts once never tried it.
        the pulses follow the budget unless first = the first start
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
        """Reboot the MODULE, not only the Pico: AT+CFUN=1,1 = reset
        the UE, then full functionality (AT manual 2.22); no RDY and no AT
        -> RESET_N 2.5 s (HW design 3.7). Then init() and registration.
        NVM (PSM, eDRX, COPS, iotopmode) survives both. Goes on right
        after RDY. Returns {"ok", "how", "rdy"[, "reg_s"]}."""
        util.crumb("module_reboot")
        self.log("MODULE REBOOT: AT+CFUN=1,1 (reset UE, full functionality)")
        self.expect_rdy()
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

    def psm_wake(self, init=True):
        """Wake a module sleeping in PSM by PWRKEY (HW design 3.4.2; 550 ms
        is our choice inside 500-650 ms, pitfall 86). The pwrkey budget.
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
        AT (as after RESET_N: ~16 s on the desk), init(). The pwrkey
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
        from QSCLK=1 (pitfall 122). The reset budget. A new attach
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
