# mdm.py -- shared modem helpers of the board 2A bring-up scripts t3b, t7,
# t8 (REPL / Thonny; needs bu.py): the branch on until RDY, AT commands,
# the current of one phase from the INA228 with the trip of t3_modem, the
# power-down. Not a script: import t3b_pin1 / t7_sleep.
import time

from machine import UART, Pin

import bu

I_TRIP_MA = 800              # LTE peaks are 0.5-0.6 A (MPCIe HD tab. 21)
V_TRIP = 3.0                 # MPCIe HD tab. 6: VCC_3V3 3.0-3.6 V
N_TRIP = 10                  # samples in a row, about 0.1 s
I0_MA = -0.0068              # INA228 offset, JP1 open (t2, 22. 12. 2026).
#                              Not the zero with the card in: that one holds
#                              the real current of the 3V3_P pull-ups
QPOWD_MAX_S = 65             # AT manual 11.1: then the supply may be cut


class Trip(Exception):
    pass


class Modem:
    def __init__(self):
        self.p = bu.safe()
        self.bus = bu.i2c()
        bu.ina_setup(self.bus)
        time.sleep_ms(50)
        self.u = None
        self.bad = 0
        self.armed = False
        self.reset()

    # ---------- current ----------
    def reset(self):
        self.n, self.s, self.ss = 0, 0.0, 0.0
        self.i_max, self.v_min = -1e9, 1e9

    def take(self):
        i = bu.current_ma(self.bus) - I0_MA
        v = bu.vbus_v(self.bus)
        self.n += 1
        self.s += i
        self.i_max = max(self.i_max, i)
        self.v_min = min(self.v_min, v)
        if self.armed:
            self.bad = self.bad + 1 if i > I_TRIP_MA or v < V_TRIP else 0
            if self.bad >= N_TRIP:
                raise Trip("%.0f mA, %.3f V" % (i, v))
        return i

    def mean(self):
        return self.s / max(1, self.n)

    def run(self, s):
        """Samples for s seconds. Nothing is written to the UART."""
        self.reset()
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < s * 1000:
            self.take()
            time.sleep_ms(8)
        return self.mean()

    def phase(self, name, settle_s, s):
        """settle_s dropped, then the mean / max of s seconds, printed."""
        self.run(settle_s)
        m = self.run(s)
        bu.info(name, "mean %8.3f mA  max %7.2f mA  (%d s)"
                % (m, self.i_max, s))
        return m

    # ---------- UART ----------
    def wait_for(self, words, ms, buf=b""):
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < ms:
            d = self.u.read()
            if d:
                buf += d
            if any(w in buf for w in words):
                break
            self.take()
            time.sleep_ms(8)
        return buf, time.ticks_diff(time.ticks_ms(), t0)

    def at(self, cmd, ms=1000):
        self.u.read()
        self.u.write(cmd + "\r")
        buf, _ = self.wait_for((b"OK\r\n", b"ERROR"), ms)
        time.sleep_ms(20)
        return text(buf + (self.u.read() or b""))

    # ---------- power ----------
    def start(self):
        """The branch on, RDY, AT, nwscanmode 3. -> True = answers."""
        self.armed = False
        bu.branch(True)
        t_on = time.ticks_ms()
        self.u = UART(0, baudrate=115200, tx=Pin(0), rx=Pin(1), timeout=0,
                      rxbuf=2048, txbuf=2048)
        time.sleep_ms(100)           # tR 11.5 ms, C18 at the card
        self.reset()
        self.bad = 0
        self.armed = True
        buf, _ = self.wait_for((b"RDY\r\n",), 30000)
        t = time.ticks_diff(time.ticks_ms(), t_on)
        bu.check("RDY after the branch on", "<= 30000 ms", "%d ms" % t,
                 b"RDY" in buf)
        self.wait_for((b"APP RDY",), 3000, buf)
        for _ in range(5):
            if "OK" in self.at("AT"):
                break
            time.sleep_ms(500)
        else:
            bu.check("AT", "OK", "silent", False)
            return False
        r = line(self.at('AT+QCFG="nwscanmode"'), "+QCFG")
        return bu.check("nwscanmode (no 2G)", "3", r.split(",")[-1],
                        r.endswith(",3"))

    def power_down(self):
        self.u.read()
        self.u.write("AT+QPOWD=1\r")
        buf, t = self.wait_for((b"POWERED DOWN",), QPOWD_MAX_S * 1000)
        return bu.check("POWERED DOWN", "<= %d s" % QPOWD_MAX_S,
                        "%d ms" % t, b"POWERED DOWN" in buf)

    def off(self):
        self.armed = False
        if self.u:
            self.u.deinit()
            self.u = None
        bu.branch(False)
        print("-- the modem branch is off")


def text(b):
    return "".join(chr(c) for c in b if c in (10, 13) or 32 <= c < 127)


def line(r, word):
    """The first line of the answer that holds word (not the echo)."""
    for x in r.replace("\r", "\n").split("\n"):
        if word in x and not x.startswith("AT"):
            return x.strip()
    return "-"


def main(name, body):
    """Runs body(modem); whatever happens, the branch goes off."""
    m = Modem()
    try:
        body(m)
    except Trip as e:
        bu.check("current / voltage", "<= %d mA, >= %.1f V"
                 % (I_TRIP_MA, V_TRIP), str(e), False)
    except KeyboardInterrupt:
        print("-- stopped")
    finally:
        m.off()
    bu.done(name)
    return m
