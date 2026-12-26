# mnet.py -- board 2A bring-up with a SIM: class Net(mdm.Modem) for t7c_net,
# t8_psm and t8_noc (needs bu.py, mdm.py). Every received line is kept with
# its time, the charge comes from the INA228 CHARGE register (SLYS021A
# 7.6.1.11: 40 bits, signed, 1 LSB = CURRENT_LSB in C), so nothing is lost
# between two samples. Home profile: NB-IoT only, TMCZ. No IMSI, ICCID or
# IP address is ever printed. Not a script.
import gc
import time

from machine import UART, Pin

import bu
import mdm

APN = "your.apn"
PLMN = "23001"               # TMCZ grants T3412 1 h, VF 4 h at least
ACT_NB = 9                   # <AcT> of AT+COPS: NB-S1
T3412_S, T3412_BITS = 3600, "00100001"       # 1 x 1 h (TS 24.008 10.5.163a)
T3324_S, T3324_BITS = 10, "00000101"         # 5 x 2 s (10.5.163)
PULSE_MS = 550               # PERST# = PWRKEY; 500-650 ms (pitfall 86)
REG_S = 300
# NB-IoT bands (QCFG manual 3.1.1.4, hex, bit = band - 1). The first search
# over all bands takes minutes even with a good signal (Network Searching
# Scheme V1.0 tab. 3: B20 alone 13 s, 67 s and 157 s for SNR 0, 1, 2).
B20 = "80000"                # both Czech NB-IoT networks (kit)
EUROPE = "80084"             # B3 + B8 + B20, tab. 6 of the same document
KEEP = 60


class Net(mdm.Modem):
    def __init__(self):
        self.lines = []
        self.tail = b""
        self.t0 = time.ticks_ms()
        self.psm_on = False          # CPSMS=1 is in the card
        self.q0, self.tq = 0, time.ticks_ms()
        super().__init__()

    # ---------- charge ----------
    def _charge(self):
        b = self.bus.readfrom_mem(bu.INA, 0x0A, 5)
        v = 0
        for x in b:
            v = (v << 8) | x
        return v - (1 << 40) if v & (1 << 39) else v

    def reset(self):
        super().reset()
        self.q0, self.tq = self._charge(), time.ticks_ms()

    def charge(self):
        """(mean mA by CHARGE, energy mJ, seconds) since reset()."""
        dq = self._charge() - self.q0
        s = max(0.001, time.ticks_diff(time.ticks_ms(), self.tq) / 1000)
        ma = dq * bu.I_LSB_A * 1000 / s - mdm.I0_MA
        v = bu.vbus_v(self.bus)
        return ma, ma * v * s, s

    def phase(self, name, settle_s, s):
        self.idle(settle_s)
        self.reset()
        self.idle(s)
        ma, mj, _ = self.charge()
        bu.info(name, "%8.3f mA (samples %.3f, max %.1f), %d s"
                % (ma, self.mean(), self.i_max, s))
        return ma

    # ---------- lines ----------
    def since(self, t=None):
        return time.ticks_diff(time.ticks_ms(),
                               self.t0 if t is None else t) / 1000

    def poll(self):
        """One sample and the lines that came."""
        self.last = self.take()
        d = self.u.read() if self.u else None
        new = []
        if d:
            self.tail += d
            p = self.tail.split(b"\n")
            self.tail = p[-1][-200:]
            for x in p[:-1]:
                s = mdm.text(x).strip()
                if s:
                    new.append(s)
                    self.lines.append((time.ticks_ms(), s))
            self.lines = self.lines[-KEEP:]
        return new

    def idle(self, s):
        """Read only for s seconds. -> the lines."""
        t, out = time.ticks_ms(), []
        while self.since(t) < s:
            for x in self.poll():
                out.append(x)
                self.urc(x)
            time.sleep_ms(6)
        return out[-KEEP:]

    def urc(self, x):
        print("   %7.1f s  %s" % (self.since(), hide(x)))

    def wait_line(self, words, s):
        """The first line with one of words within s. -> (line, s)."""
        t = time.ticks_ms()
        while self.since(t) < s:
            for x in self.poll():
                self.urc(x)
                for w in words:
                    if w in x:
                        return x, self.since(t)
            time.sleep_ms(6)
        return None, self.since(t)

    def at(self, cmd, ms=1000):
        """The answer up to OK / ERROR as one text; URCs stay in lines."""
        self.poll()
        self.u.write(cmd + "\r")
        t, out = time.ticks_ms(), []
        while time.ticks_diff(time.ticks_ms(), t) < ms:
            end = False
            for x in self.poll():
                out.append(x)
                if x == "OK" or "ERROR" in x:
                    end = True
            if end:
                break
            time.sleep_ms(6)
        return "\n".join(out)

    def ask(self, cmd, word, ms=1000):
        r = mdm.line(self.at(cmd, ms), word)
        return None if r == "-" else r[r.find(word) + len(word):].strip()

    # ---------- the network ----------
    def sim(self):
        for _ in range(10):
            r = self.at("AT+CPIN?", 5000)
            if "READY" in r:
                break
            time.sleep_ms(1000)
        return bu.check("SIM (AT+CPIN?)", "READY",
                        mdm.line(r, "+C"), "READY" in r)

    def psm_version(self):
        """<PSM_version> 4 in the NVM: Rel-12 PSM (pitfalls 74, 84: the
        write of CPSMS=1 makes 8 of it, it takes effect after a boot).
        True = it was right already."""
        r = self.ask("AT+QPSMCFG?", "+QPSMCFG:") or "-"
        if r.replace(" ", "") == "20,4":
            return True
        self.at("AT+QPSMCFG=20,4")
        print("   QPSMCFG %s -> 20,4" % r)
        return False

    def setup(self):
        """APN, NB-IoT only on the European bands, eDRX off."""
        r = self.at("AT+CGDCONT?")
        if APN not in r:
            self.at('AT+CGDCONT=1,"IP","%s"' % APN)
            print("   APN written: %s" % APN)
        self.at("AT+CEDRXS=0")
        if (self.ask('AT+QCFG="iotopmode"', '"iotopmode",') or "") != "1":
            self.at('AT+QCFG="iotopmode",1,1')
            print("   iotopmode -> 1 (NB-IoT only)")
        r = (self.ask('AT+QCFG="band"', '"band",') or "-").split(",")[-1]
        if r.lower().replace("0x", "").lstrip("0") != EUROPE:
            self.bands(EUROPE)

    def urcs(self):
        """Lost with every start of the module."""
        self.at("AT+CEREG=4")
        self.at("AT+QCSCON=1")
        self.at('AT+QCFG="psm/urc",1')

    def cfun(self, n):
        return "OK" in self.at("AT+CFUN=%d" % n, 15000)

    def stat(self):
        r = self.ask("AT+CEREG?", "+CEREG:")
        return stat_of(r) if r else None

    def bands(self, nb, now=1):
        """The NB-IoT bands; GSM and eMTC stay (0 = no change)."""
        r = self.ask('AT+QCFG="band"', '"band",') or "-"
        ok = "OK" in self.at('AT+QCFG="band",0,0,%s,%d' % (nb, now))
        print("   NB-IoT bands %s -> %s %s"
              % (r.split(",")[-1], nb, "" if ok else "!! refused"))

    def started(self):
        """The RDY of a start asked for: rebooted() must not see it."""
        self.lines = []

    def rebooted(self):
        """RDY without a power-on: the module restarted by itself."""
        for k, (_t, x) in enumerate(self.lines):
            if x.endswith("RDY") and not x.startswith("APP"):
                self.lines = self.lines[k + 1:]
                print("   !! the module restarted, 3V3_MDM min %.3f V, max "
                      "%.0f mA" % (self.v_min, self.i_max))
                if not any("APP RDY" in y for _t, y in self.lines):
                    self.wait_line(("APP RDY",), 5)
                self.urcs()
                return True
        return False

    def wait_reg(self, s, step=0.5):
        """-> seconds or None."""
        t, note = time.ticks_ms(), 30
        while self.since(t) < s:
            st = self.stat()
            if st in ("1", "5"):
                return self.since(t)
            self.rebooted()
            if self.since(t) > note:
                note += 30
                print("   %.0f s: CEREG %s, %s, max %.0f mA, min %.3f V"
                      % (self.since(t), st, self.ask("AT+QCSQ", "+QCSQ:"),
                         self.i_max, self.v_min))
            self.idle(step)
        return None

    def cell(self):
        """(plmn, band text, RSRP) or Nones."""
        r = self.ask("AT+QNWINFO", "+QNWINFO:")
        p = [x.strip().strip('"') for x in (r or "").split(",")]
        q = (self.ask("AT+QCSQ", "+QCSQ:") or "").split(",")
        try:
            rsrp = int(q[2])
        except (IndexError, ValueError):
            rsrp = None
        return (p[1], p[0] + " " + p[2], rsrp) if len(p) >= 3 \
            else (None, r, rsrp)

    def lock(self, plmn=PLMN, act=ACT_NB):
        """AT+COPS=1 on one network, <AcT> 9 = NB-IoT (AT manual 6.1: 8 is
        eMTC). The answer may take 180 s, nothing else is asked meanwhile."""
        self.poll()
        print('   AT+COPS=1,2,"%s",%d ... (up to 3 min)' % (plmn, act))
        self.u.write('AT+COPS=1,2,"%s",%d\r' % (plmn, act))
        t = time.ticks_ms()
        while self.since(t) < 185:
            x, _ = self.wait_line(("OK", "ERROR", "RDY"), 30)
            if x is None:
                print("   %.0f s, max %.0f mA, min %.3f V"
                      % (self.since(t), self.i_max, self.v_min))
                continue
            if x.endswith("RDY"):
                self.rebooted()
                return False
            return x == "OK" and self.wait_reg(60) is not None
        return False

    def home(self):
        """Locked to TMCZ NB-IoT, whatever was there before. Up to 4 tries:
        +CME ERROR 13 = the SIM is not ready yet (t7d_catm, 25. 12.)."""
        for _ in range(4):
            if self.lock():
                break
            self.idle(8)
        got = self.cell()[0]
        return bu.check("network", PLMN, got, got == PLMN)

    def ip(self):
        """The address of context 1, for a comparison only."""
        return self.ask("AT+CGPADDR=1", "+CGPADDR:")

    def ping(self, s=20):
        """QIACT + one ping. -> ms or None."""
        if ",1," not in (self.ask("AT+QIACT?", "+QIACT:") or ""):
            self.at("AT+QIACT=1", 60000)
        self.at('AT+QPING=1,"8.8.8.8",%d,1' % s)
        x, _ = self.wait_line(("+QPING:",), s + 5)
        p = (x or "").split(",")
        return int(p[3]) if len(p) >= 4 and p[0].endswith("0") else None

    # ---------- PSM ----------
    def arm(self):
        """The lock to TMCZ, a PSM request with a fresh registration, then
        PSM POWER DOWN. -> True = the module sleeps with the T3412 asked
        for (another one would make the night test wrong)."""
        if not self.home():
            return False
        self.cfun(0)
        self.urcs()
        self.psm_on = True
        self.at('AT+CPSMS=1,,,"%s","%s"' % (T3412_BITS, T3324_BITS))
        self.psm_version()
        self.cfun(1)
        t = self.wait_reg(REG_S)
        if t is None:
            return bu.check("registration", "<= %d s" % REG_S, "none", False)
        g = self.ask("AT+QPSMS?", "+QPSMS:")
        print("   registered in %.1f s on %s, QPSMS %s"
              % (t, self.cell()[0], g))
        p = [x.strip().strip('"') for x in (g or "").split(",")]
        if len(p) >= 5 and p[3].isdigit() and int(p[3]) != T3412_S:
            return bu.check("T3412 of the network", "%d s" % T3412_S,
                            p[3], False)
        return self.asleep(60)

    def asleep(self, s):
        x, t = self.wait_line(("PSM POWER DOWN",), s)
        return bu.check("PSM POWER DOWN", "<= %d s" % s,
                        "%.1f s" % t if x else "none", x is not None)

    def perst(self):
        """PERST# low PULSE_MS. -> the real width in ms."""
        gc.collect()
        gc.disable()
        rst = self.p["MDM_RST"]
        t = time.ticks_us()
        rst.value(1)
        time.sleep_ms(PULSE_MS)
        rst.value(0)
        w = time.ticks_diff(time.ticks_us(), t) / 1000
        gc.enable()
        return w

    def finish(self):
        """The card back to CPSMS=0. A new start first: a module that may
        sleep gets no AT."""
        self.off()
        time.sleep_ms(2000)
        if not self.start():
            return
        self.at("AT+CPSMS=0", 3000)
        r = self.ask("AT+CPSMS?", "+CPSMS:", 3000) or "-"
        self.psm_on = not bu.check("CPSMS back to 0", "0", r[:1],
                                   r[:1] == "0")
        self.power_down()

    def start_quiet(self):
        """The branch on and RDY, nothing else (its energy is measured)."""
        bu.branch(True)
        self.u = UART(0, baudrate=115200, tx=Pin(0), rx=Pin(1), timeout=0,
                      rxbuf=2048, txbuf=2048)
        time.sleep_ms(50)
        self.bad = 0
        self.armed = True
        x, _ = self.wait_line(("RDY",), 30)
        return x is not None


def stat_of(r):
    """<stat>: the query is "4,1,...", the URC '1,"TAC",...'."""
    p = [x.strip() for x in r.split(",")]
    return p[1] if len(p) > 1 and p[1][:1].isdigit() else p[0]


def hide(x):
    """No addresses on the screen."""
    for w in ("+CGPADDR:", "+QIACT:", "+CIMI", "+QCCID"):
        if w in x:
            return w + " ..."
    return x


def main(name, body):
    m = Net()
    try:
        body(m)
    except mdm.Trip as e:
        bu.check("current / voltage", "<= %d mA, >= %.1f V"
                 % (mdm.I_TRIP_MA, mdm.V_TRIP), str(e), False)
    except KeyboardInterrupt:
        print("-- stopped")
        if m.psm_on:
            m.finish()
    finally:
        m.off()
    bu.done(name)
    return m
