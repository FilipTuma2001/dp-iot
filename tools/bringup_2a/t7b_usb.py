# t7b_usb.py -- board 2A bring-up step 7b (no SIM needed): does the card
# sleep with its USB switched off? t7 (25. 12. 2026): 26.9 mA with CFUN=0,
# QSCLK=1 and DTR high, 2.6 mA with the module off; the bare module sleeps at
# 0.575 mA (BG95 HD V1.3 tab. 40, USB disconnected). The card ties USB_VBUS
# to VBAT (MPCIe HD tab. 2, note 1), so the module always sees a USB host.
# AT+QCFGEXT="disusb" (QCFGEXT manual V1.1 2.1.2.3: at once, saved) turns the
# USB off: the value is read, the other one is tried, first at once, then
# after a restart by PERST# 550 ms (t3c). At the end the value found is
# written back. About 4 minutes. import t7b_usb
import time

from machine import Pin

import bu
import mdm

SLEEPS_MA = 10.0             # below: the module sleeps
Q = 'AT+QCFGEXT="disusb"'


def value(m):
    r = mdm.line(m.at(Q), "+QCFGEXT")
    return r.split(",")[-1] if "," in r else None


def sleep_ma(m, name):
    """CFUN=0, QSCLK=1, DTR high -> mean mA; awake again after it."""
    dtr = Pin(8, Pin.OUT, value=0)
    m.at("AT+CFUN=0", 15000)
    m.phase(name + ": CFUN=0", 3, 15)
    m.at("AT+QSCLK=1")
    dtr.value(1)
    i = m.phase(name + ": sleep", 5, 30)
    dtr.value(0)
    ok = False
    for _ in range(20):
        ok = "OK" in m.at("AT", 500)
        if ok:
            break
    bu.check(name + ": awake after DTR low", "OK", "OK" if ok else "-", ok)
    m.at("AT+QSCLK=0")
    m.at("AT+CFUN=1", 15000)
    return i


def restart(m):
    """QPOWD, PERST# 550 ms, RDY, AT."""
    if not m.power_down():
        return False
    m.run(3)
    m.u.read()
    m.p["MDM_RST"].value(1)
    time.sleep_ms(550)
    m.p["MDM_RST"].value(0)
    buf, _ = m.wait_for((b"RDY",), 10000)
    m.wait_for((b"APP RDY",), 3000, buf)
    return bu.check("restart by PERST# 550 ms", "OK",
                    mdm.line(m.at("AT"), "OK"), "OK" in m.at("AT"))


def body(m):
    if not m.start():
        return
    old = value(m)
    bu.info("disusb as found", old)
    if old not in ("0", "1"):
        bu.info("answer", m.at(Q).split())
        m.power_down()
        return
    new = "1" if old == "0" else "0"
    m.phase("disusb %s: radio on" % old, 2, 10)
    try:
        r = m.at("%s,%s" % (Q, new))
        bu.check("disusb = " + new, "OK", "OK" if "OK" in r else "ERROR",
                 "OK" in r)
        if "OK" in r:
            m.phase("disusb %s: radio on" % new, 2, 10)
            i = sleep_ma(m, "disusb " + new)
            if i > SLEEPS_MA and restart(m):
                bu.info("disusb after the restart", value(m))
                i = sleep_ma(m, "restarted")
            bu.info("the card sleeps with the USB off",
                    "yes, %.2f mA" % i if i <= SLEEPS_MA
                    else "NO, %.2f mA" % i)
    finally:
        Pin(8, Pin.OUT, value=0)
        m.at("AT", 500)
        m.at("%s,%s" % (Q, old))
        v = value(m)
        bu.check("disusb back to", old, v, v == old)
    m.power_down()
    time.sleep_ms(1000)


mdm.main("t7b_usb", body)
