# at.py -- the bottom layer of the modem: class At (UART + AT).
# Role: the UART (board.uart()), reading only what is waiting, lines and
#   URCs booked by EVERY read (registration, RRC release, PSM, RDY,
#   +QMTRECV), at() / at_long() / wait_urc() / read_lines(), writes in
#   chunks with the returned count checked, tick() at least every 100 ms
#   of any wait, the expected and unexpected module restarts (RDY).
# Does not: know pulses, networks or modes; touch the flash.
# Public: class At (the base of BG95); ESC, URC_TAIL_B.
# Called by: mdm_power (class Power(At)); mdm_data, mdm_reg (constants).
import time

import board
import config as cfg
import util
from atparse import cereg_stat, cereg_timers
from timers import psm_timer_of


# UART TX (measured, bench_1103a t1): ONE UART.write() takes at most
# 2081 B (txbuf 2048 + FIFO 32 + 1) and drops the rest SILENTLY. Everything
# goes through _write_all(): a loop on the returned count.
WRITE_CHUNK_B = 256
UART_MS_PER_B = 0.087          # 10 bits at 115200 Bd
ESC = b"\x1b"
# URCs that end without a newline: matched on the unfinished tail too.
PROMPTS = (">", "CONNECT")
URC_TAIL_B = 512               # kept of an unfinished line
# every read takes only what is WAITING (uart.any()). A read
# without a size returns after `timeout` (300 ms) of SILENCE: +300 ms on
# every empty read ("prompt 610 ms", pitfall 120) and no return at all
# while bytes keep coming -> no tick() -> watchdog (a hypothesis).
RX_CAP_B = 1024                # one read
RX_ITER_B = 2048               # reads in one poll step, then tick()
AT_BUF_B = 4096                # an AT answer (its tail): a stream is bounded
POLL_MS = 10                   # read resolution of the waits
TICK_MS = 100                  # tick() at least this often (test: 500)
# URC of the module falling asleep (QCFG "psm/urc", seen on the desk)
PSM_DOWN = b"PSM POWER DOWN"
# a RDY / APP RDY within this long after OUR pulse, CFUN=1,1,
# power-on or start is expected; any other is a module restart (once:
# 3 cold starts on the desk, the first TX after a quiet spell, vbus 4.19 V)
RDY_EXPECT_S = 60
APP_RDY_SAME_S = 30            # APP RDY this soon after a RDY = one boot
# +QMTRECV / +QMTSTAT booked by EVERY read (a C2D can come in any
# wait; wait_urc() drops the rest of a read)
MQ_RX_N = 8
MQ_LINE_B = 420                # a C2D line: topic ~250 B + props + payload


class At:
    def __init__(self, log=print, tick=None, sample=None):
        self._uart_open()
        self.log = log
        # tick() runs during every blocking wait (current sampling, watchdog)
        # -- without it the energy of a transmission would be missing.
        self.tick = tick
        self.sample = sample          # current in A (revive evidence)
        self.revive_log = []          # revive results not reported yet
        # pulse times per kind (ticks_ms), loaded from / saved through
        # the caller's hooks -- the modem never touches flash
        self._pl = {"pwrkey": [], "reset": []}
        self.pulse_save = None        # callable(dict kind -> [epoch]) or None
        self.rate_limited = False     # a revive/boot pulse was refused
        self.last_revive = None
        self.last_psm_timer = None    # (tau_s, act_s, ticks_ms) of +QPSMTIMER
        # what ANY read saw (_rx_seen)
        self._rx_line = b""
        self._tick_at = time.ticks_ms()
        self.psm_down_at = None       # ticks_ms of the last PSM POWER DOWN
        self.answer_at = None         # ticks_ms of the last OK / ERROR
        self._ln = 0                  # lines seen; ORDER of the two above
        self.psm_down_n = self.answer_n = None
        self.rrc_rel_at = None        # ticks_ms of the last +QCSCON: 1,0
        self.on_phase = None          # R6: meter.mark while cycle A runs
        # CEREG n=4 blind in the running point, its raw answer
        # (once per point); the trace of step 6/6 (None = off)
        self.cereg_blind = False
        self._blind_diag_done = False
        self._cereg_raw = None
        self._trace = None
        self.last_cereg_urc = None    # (act_s, tau_s, ticks_ms) from +CEREG
        self.reg_seen_at = None       # ticks_ms of a +CEREG <stat> 1/5
        # reference currents (mA): sliding mean of cycle A (modes)
        # and the mean right before the running PSM point
        self.i_ref_ma = None
        self._i_point_ma = None
        self.lock_target = None       # (plmn, rat) of the running mode C
        # radio state from the LAST verified AT+CFUN (None =
        # unknown) and "eDRX provably off" since the last request
        self.radio_is_on = None
        self._edrx_off_ok = False
        self.reg_lost_at = None       # ticks_ms of a +CEREG <stat> 0/2 (E5)
        self._urc_tail = ""           # urc_lines(): unfinished line
        # module restarts nobody asked for (ops.mdm_rdy)
        self.mdm_rdy_n = 0
        self.mdm_rdy_at = None        # crumb of the last one ("A/qmtopen")
        self.need_init = False        # init() due at the next safe point
        self._rdy_last = None
        self.expect_rdy()             # the start: the module may boot now
        self.mq_rx = []               # (ticks, b"+QMTRECV: ...")

    def _uart_open(self):
        self.uart = board.uart()

    # ---------- basic AT ----------
    def _tick_now(self):
        self._tick_at = time.ticks_ms()
        if self.tick:
            try:
                self.tick()
            except Exception:
                pass            # measuring must not break communication

    def _sleep(self, seconds):
        """Wait in 100 ms steps with tick() in between."""
        end = time.ticks_add(time.ticks_ms(), int(seconds * 1000))
        while True:
            left = time.ticks_diff(end, time.ticks_ms())
            if left <= 0:
                return
            time.sleep_ms(left if left < 100 else 100)
            self._tick_now()

    def _pause(self, ms=POLL_MS):
        """One poll step of a wait: sleep `ms`, tick() when TICK_MS passed."""
        while ms > 0:
            step = ms if ms < TICK_MS else TICK_MS
            time.sleep_ms(step)
            ms -= step
            if time.ticks_diff(time.ticks_ms(), self._tick_at) >= TICK_MS:
                self._tick_now()

    def _rd(self, cap=RX_CAP_B):
        """The bytes WAITING in the RX buffer, at most cap -- never a
        wait. Everything read passes _rx_seen() (URC bookkeeping)."""
        try:
            n = self.uart.any()
        except Exception:
            n = 0
        if not n:
            return b""
        d = self.uart.read(min(n, cap)) or b""
        if d:
            self._rx_seen(d)
        return d

    def _rx_all(self, limit=RX_ITER_B):
        """What is waiting now, up to `limit` bytes (a stream cannot keep a
        caller away from tick())."""
        out = b""
        while len(out) < limit:
            d = self._rd()
            if not d:
                break
            out += d
        return out

    def _drain(self):
        """Discard what is waiting before a command (a stale URC is not an
        answer). Bounded and without a wait; URCs are still booked."""
        return len(self._rx_all(AT_BUF_B))

    def _rx_seen(self, d):
        """The bookkeeping of EVERY read: the last OK/ERROR (the module
        answered), PSM POWER DOWN, +QPSMTIMER and +CEREG with PSM timers --
        a URC that fell into a flush before a command is not lost."""
        lines = (self._rx_line + d).split(b"\n")
        self._rx_line = lines.pop()[-URC_TAIL_B:]
        now = time.ticks_ms()
        for ln in lines:
            s = ln.strip()
            if not s:
                continue
            self._ln += 1
            if s == b"OK" or b"ERROR" in s:
                self.answer_at, self.answer_n = now, self._ln
            elif PSM_DOWN in s:
                self.psm_down_at, self.psm_down_n = now, self._ln
            elif s.startswith(b"+QPSMTIMER:"):
                pt = psm_timer_of(s.decode("utf-8", "ignore"))
                if pt:
                    self.last_psm_timer = (pt[0], pt[1], now)
            elif s == b"RDY" or s == b"APP RDY":
                self._rdy_line(s, now)
            elif s.startswith(b"+QMTRECV:") or s.startswith(b"+QMTSTAT:"):
                self.mq_rx.append((now, s[:MQ_LINE_B]))
                del self.mq_rx[:-MQ_RX_N]
            elif s.startswith(b"+QCSCON:") \
                    and s.replace(b" ", b"").endswith(b"1,0"):
                # RRC release (T3324 starts). The FIRST one after a reset
                # (None): the point of ACT_LOW, the TX of cycle A
                if self.rrc_rel_at is None:
                    self.rrc_rel_at = now
                    self._phase("rel")
            elif s.startswith(b"+CEREG:"):
                txt = s.decode("utf-8", "ignore")
                st = cereg_stat(txt)
                if st in ("1", "5"):
                    self.reg_seen_at = now
                elif st in ("0", "2"):
                    self.reg_lost_at = now     # E5: an attach after a wake
                g = cereg_timers(txt)
                if g:
                    self.last_cereg_urc = (g["granted_act_s"],
                                           g["granted_tau_s"], now)

    def _phase(self, name):
        """R6: a phase boundary of cycle A to the meter (None = off)."""
        f = self.on_phase
        if f is not None:
            try:
                f(name)
            except Exception:
                pass

    def expect_rdy(self, seconds=RDY_EXPECT_S):
        """We are about to make the module boot (pulse, CFUN=1,1,
        power-on, start) -- its RDY is not an event."""
        self._rdy_ok_until = time.ticks_add(time.ticks_ms(),
                                            int(seconds * 1000))

    def _rdy_line(self, s, now):
        """A RDY nobody asked for = the module restarted by itself
        (brown-out?). Counted once per boot, init() at the next safe
        point (after_rdy): QCSCON, CEREG=4 and the SSL/MQTT settings are
        gone (once: no QCSCON -> cut tails in the bench)."""
        if time.ticks_diff(self._rdy_ok_until, now) > 0:
            return
        if s == b"APP RDY" and self._rdy_last is not None and \
                time.ticks_diff(now, self._rdy_last) < APP_RDY_SAME_S * 1000:
            return
        self._rdy_last = now
        self.mdm_rdy_n += 1
        self.mdm_rdy_at = util.crumb_now()
        self.need_init = True
        self.log("!! module restarted (unsolicited %s) during %s"
                 % (s.decode(), self.mdm_rdy_at))

    def after_rdy(self):
        """The init of a revive after an unsolicited restart -- at a
        safe point (start of A, before QMTOPEN). True when it ran."""
        if not self.need_init:
            return False
        self.need_init = False
        self.log("  module restarted -> init, registration, PDP, SSL/MQTT")
        self.init(pulse=False)
        self.wait_reg(30)
        if not self.pdp_active():
            self.activate_pdp()
        if getattr(self, "_ca", None):
            self.tls_setup(self._ca)
        return True

    def _write_all(self, data):
        """Write ALL of data: 256 B chunks in a loop on the RETURNED count
        (one write() takes 2081 B and drops the rest). Gives up after
        twice the line time + 0.5 s. Returns the bytes written."""
        if isinstance(data, str):
            data = data.encode()
        n, done = len(data), 0
        limit_ms = int(n * UART_MS_PER_B * 2) + 500
        t0 = time.ticks_ms()
        while done < n:
            w = self.uart.write(data[done:done + WRITE_CHUNK_B]) or 0
            done += w
            if done >= n or time.ticks_diff(time.ticks_ms(), t0) > limit_ms:
                break
            if w == 0:
                self._sleep(0.01)          # TX buffer full: let it drain
        if done < n:
            self.log("!! UART wrote %d of %d B" % (done, n))
        return done

    def _esc(self):
        """Esc (0x1B): cancels a '>' input (MQTT AN 3.2.8: "tap Esc to
        cancel"); harmless in command mode (bench t4). True when the
        module answered OK = it WAS stuck in '>'."""
        self._drain()
        self.uart.write(ESC)
        self._sleep(0.3)
        r = self._rx_all()
        return bool(r) and b"OK" in r

    def _answer(self, timeout_s, poll_ms=POLL_MS):
        """Read the answer in pieces until the FINAL line (OK/ERROR --
        "OK" can be part of an operator name) or timeout_s. The buffer keeps
        its last AT_BUF_B bytes. Returns the text ("" = nothing)."""
        buf = b""
        t0 = time.ticks_ms()
        while True:
            d = self._rx_all()
            if d:
                buf = (buf + d)[-AT_BUF_B:]
                if b"\r\nOK" in buf or b"ERROR" in buf:
                    break
            if time.ticks_diff(time.ticks_ms(), t0) >= timeout_s * 1000:
                break
            self._pause(poll_ms)
        return buf.decode("utf-8", "ignore")

    def at(self, cmd, wait=0.8, expect="OK", quiet=True):
        """AT command; `wait` is the LONGEST wait (an older firmware always
        waited all of it and then read once)."""
        self._drain()
        t0 = time.ticks_ms()
        self._write_all(cmd + "\r")
        resp = self._answer(wait)
        if self._trace is not None:
            self._trace_add(cmd, t0, resp)
        if not quiet:
            self.log(">>", cmd[:40], "->", resp.replace("\r\n", " | ")[:100])
        if expect and expect not in resp:
            return None
        return resp

    def at_long(self, cmd, timeout_s=180, poll_s=0.2):
        """Command with a long response; reads continuously and ends on
        OK/ERROR. poll_s is the RESOLUTION when timing is measured around
        it (pitfall 77). Returns the whole response or None."""
        self._drain()
        t0 = time.ticks_ms()
        self._write_all(cmd + "\r")
        s = self._answer(timeout_s, max(1, int(poll_s * 1000)))
        if self._trace is not None:
            self._trace_add(cmd, t0, s)
        return s or None

    def _trace_add(self, cmd, t0, resp):
        """One "<cmd> <ms>ms <answer>" -- short, for diag.step6."""
        a = " ".join((resp or "-").split())
        self._trace.append("%s %dms %s" % (cmd[3:16],
                                           time.ticks_diff(time.ticks_ms(),
                                                           t0), a[:28]))

    def wait_urc(self, prefix, timeout_s=60, stop_on=("ERROR",), accept=None):
        """Wait for a line starting with `prefix`; returns it or None.
        stop_on ends the wait when the command failed and the URC will
        never come (a closed MQTT client used to cost 2 x 15 s). accept
        (line -> bool) skips matching lines that are not the answer yet.
        Only COMPLETE lines are matched and only the unfinished tail is
        kept; the prompts '>' / CONNECT have no newline."""
        tail = ""
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < timeout_s * 1000:
            d = self._rx_all()
            if d:
                lines = (tail + d.decode("utf-8", "ignore")).split("\n")
                tail = lines.pop()[-URC_TAIL_B:]
                for line in lines:
                    line = line.strip()
                    if line.startswith(prefix) and (
                            accept is None or accept(line)):
                        return line
                    for tok in stop_on:
                        if tok in line:
                            return None
                if prefix in PROMPTS and tail.strip().startswith(prefix):
                    return tail.strip()
            self._pause()             # 10 ms resolution (prompt_ms)
        return None

    def read_lines(self, line, timeout_s):
        """READ ONLY until line(x) returns True for a complete line, or
        timeout_s. Every line is seen (wait_urc() returns at its match and
        drops the rest of that read -- the dnsgip address and the ping
        lines come in one read). Returns True when line() ended
        it."""
        tail = ""
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < timeout_s * 1000:
            d = self._rx_all()
            if d:
                ls = (tail + d.decode("utf-8", "ignore")).split("\n")
                tail = ls.pop()[-URC_TAIL_B:]
                for x in ls:
                    x = x.strip()
                    if x and line(x):
                        return True
            self._pause()
        return False

    @staticmethod
    def payload(resp, prefix):
        for l in (resp or "").splitlines():
            l = l.strip()
            if l.startswith(prefix):
                return l[len(prefix):].strip()
        return None

    # ---------- network ----------
    def urc_cfg(self):
        """Enable URCs. NOT persistent across AT+CFUN=0/1 (pitfall 3b):
        call from init() and cfun_cycle()."""
        self.at("AT+QCSCON=1", expect=None)
        self.at('AT+QCFG="psm/urc",1', expect=None)
        self.at("AT+CEREG=4", wait=0.5, expect=None)

    def at_ready(self, tries=None):
        """Does the module answer AT? One query must not decide (pitfall 70)."""
        n = max(1, cfg.MODEM_AT_TRIES if tries is None else tries)
        for i in range(n):
            if self.at("AT", wait=0.5) is not None:
                return True
            if i + 1 < n:
                self._sleep(1)
        return False
