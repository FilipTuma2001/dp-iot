# t3_modem.py -- board 2A bring-up step 3: the first power-on of the card.
# The modem branch on, RDY on the UART within 30 s, ATI, AT+IFC? (flow
# control off: 0,0 -- AT manual 3.3), nwscanmode = 3 (LTE only, QCFG manual
# 3.1.1.1; written when different: the board is not made for the 2 A peaks
# of 2G) and the three AT+QCFG of the card READ only (3.1.2.3 / 3.1.2.4 /
# 3.1.2.6; the firmware writes them). The INA228 replaces an ammeter in JP1
# (its mA range would brown out the card, F9): the zero, the start, 10 s of
# idle, the power-down. Above I_TRIP_MA or below V_TRIP the branch goes off.
# Then the branch stays on for the multimeter until Enter; the end is
# AT+QPOWD=1 (AT manual 11.1) and the branch off. First run WITHOUT a SIM:
# the card does not register and does not transmit.
# JP2, JP3, JP4, JP5 and JP1 closed, the cell in, SW1 on, the LTE antenna
# on MAIN. import t3_modem
import time

from machine import UART, Pin

import bu

I_TRIP_MA = 800              # LTE peaks are 0.5-0.55 A (MPCIe HD 6.6)
V_TRIP = 3.0                 # MPCIe HD tab. 6: VCC_3V3 3.0-3.6 V
N_TRIP = 10                  # samples in a row, about 0.1 s
QPOWD_MAX_S = 65             # AT manual: then the supply may be cut


class Trip(Exception):
    pass


class Meter:
    """Mean / max current and min VBUS of one phase, and the trip."""

    def __init__(self, bus):
        self.bus = bus
        self.i0 = 0.0
        self.bad = 0
        self.armed = False
        self.reset()

    def reset(self):
        self.n, self.s, self.i_max, self.v_min = 0, 0.0, -1e9, 1e9

    def take(self):
        i = bu.current_ma(self.bus) - self.i0
        v = bu.vbus_v(self.bus)
        self.n += 1
        self.s += i
        self.i_max = max(self.i_max, i)
        self.v_min = min(self.v_min, v)
        if self.armed:
            self.bad = self.bad + 1 if i > I_TRIP_MA or v < V_TRIP else 0
            if self.bad >= N_TRIP:
                raise Trip("%.0f mA, %.3f V" % (i, v))

    def run(self, ms):
        self.reset()
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < ms:
            self.take()
            time.sleep_ms(8)

    def text(self):
        return "mean %.2f mA, max %.1f mA, VBUS min %.3f V" % (
            self.s / max(1, self.n), self.i_max, self.v_min)


def wait_for(u, m, words, ms, buf=b""):
    """Reads the UART until one of words or ms -> (buf, ms spent)."""
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < ms:
        d = u.read()
        if d:
            buf += d
        if any(w in buf for w in words):
            break
        m.take()
        time.sleep_ms(8)
    return buf, time.ticks_diff(time.ticks_ms(), t0)


def at(u, m, cmd, ms=1000):
    u.read()
    u.write(cmd + "\r")
    buf, _ = wait_for(u, m, (b"OK\r\n", b"ERROR"), ms)
    time.sleep_ms(20)
    buf += u.read() or b""
    return "".join(chr(c) for c in buf if c in (10, 13) or 32 <= c < 127)


def line(r, word):
    """The first line of the answer that holds word (not the echo)."""
    for x in r.replace("\r", "\n").split("\n"):
        if word in x and not x.startswith("AT"):
            return x.strip()
    return "-"


def talk(u, m, p):
    """Everything between RDY and the power-down."""
    ok = False
    for _ in range(5):
        ok = "OK" in at(u, m, "AT")
        if ok:
            break
        time.sleep_ms(500)
    if not bu.check("AT", "OK", "OK" if ok else "silent", ok):
        return False
    r = at(u, m, "ATI")
    bu.check("ATI", "BG95-M3", line(r, "BG95-M3"), "BG95-M3" in r)
    bu.info("firmware", line(r, "Revision"))
    r = at(u, m, "AT+IFC?")
    bu.check("AT+IFC?", "+IFC: 0,0", line(r, "+IFC"), "+IFC: 0,0" in r)
    bu.info("SIM (without one: ERROR)", line(at(u, m, "AT+CPIN?", 5000), "+C"))
    r = line(at(u, m, 'AT+QCFG="nwscanmode"'), "+QCFG")
    bu.info("nwscanmode as found", r)
    if not r.endswith(",3"):
        at(u, m, 'AT+QCFG="nwscanmode",3,1')
        r = line(at(u, m, 'AT+QCFG="nwscanmode"'), "+QCFG")
    bu.check("nwscanmode (no 2G)", "3", r.split(",")[-1], r.endswith(",3"))
    for name in ("iotopmode", "risignaltype", "urc/ri/other", "ledmode"):
        bu.info("QCFG " + name, line(at(u, m, 'AT+QCFG="%s"' % name),
                                     "+QCFG"))
    m.run(10000)
    bu.info("10 s after the start", m.text())
    bu.info("MDM_RI", p["MDM_RI"].value())
    bu.info("MDM_LED (LED_WWAN#)", p["MDM_LED"].value())
    return True


def power_down(u, m):
    m.reset()
    u.read()
    u.write("AT+QPOWD=1\r")
    buf, t = wait_for(u, m, (b"POWERED DOWN",), QPOWD_MAX_S * 1000)
    bu.check("POWERED DOWN", "<= %d s" % QPOWD_MAX_S, "%d ms" % t,
             b"POWERED DOWN" in buf)
    time.sleep_ms(1000)
    m.run(1000)
    bu.info("card, module off", m.text())


def run():
    p = bu.safe()
    bus = bu.i2c()
    bu.ina_setup(bus)
    m = Meter(bus)
    u = None
    m.run(500)
    m.i0 = m.s / m.n
    bu.check("zero, branch off", "|i| <= 0.05 mA", "%.4f mA" % m.i0,
             abs(m.i0) <= 0.05)
    if not bu.check("BUCK_PG", 1, p["BUCK_PG"].value(),
                    p["BUCK_PG"].value() == 1):
        return
    try:
        bu.branch(True)
        t_on = time.ticks_ms()
        u = UART(0, baudrate=115200, tx=Pin(0), rx=Pin(1), timeout=0,
                 rxbuf=2048, txbuf=2048)
        time.sleep_ms(100)               # tR 11.5 ms, 470 uF on the card
        m.reset()
        m.armed = True
        buf, _ = wait_for(u, m, (b"RDY\r\n",), 30000)
        t_rdy = time.ticks_diff(time.ticks_ms(), t_on)
        bu.check("RDY after the branch on", "<= 30000 ms", "%d ms" % t_rdy,
                 b"RDY" in buf)
        bu.info("start", m.text())
        buf, _ = wait_for(u, m, (b"APP RDY",), 5000, buf)
        bu.info("UART so far", buf[-60:])
        if talk(u, m, p):
            print("-- the branch is on: measure with the multimeter now")
            input("-- Enter = power down ")
            power_down(u, m)
    except Trip as e:
        bu.check("current / voltage", "<= %d mA, >= %.1f V"
                 % (I_TRIP_MA, V_TRIP), e, False)
    finally:
        m.armed = False
        if u:
            u.deinit()
        bu.branch(False)
        print("-- the modem branch is off")
    time.sleep_ms(1000)
    v = bu.vbus_v(bus)
    bu.check("VBUS branch off again", "< 0.3 V", "%.3f V" % v, v < 0.3)


try:
    run()
except KeyboardInterrupt:
    print("-- stopped")
bu.done("t3_modem")
