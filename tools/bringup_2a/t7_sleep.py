# t7_sleep.py -- board 2A bring-up step 7, part a (no SIM needed): what the
# card draws at 3.3 V in each state; the BG95 HD gives the bare module only
# (V1.3 tab. 40: CFUN=0 in sleep 0.575 mA, off 13 uA) and the Mini PCIe HD
# nothing. Radio on, CFUN=0, sleep (QSCLK=1, DTR high), DTR low -> OK, then
# the module off -- first with the UART lines as they are, then released
# (the pull-ups of the card feed a low RTS / DTR). Nothing is written to the
# UART while DTR is high. About 5 minutes. import t7_sleep
import time

from machine import Pin

import bu
import mdm

WAKES = 5


def wake_ms(m, dtr):
    """DTR low, AT every 50 ms until OK. -> ms or None."""
    m.u.read()
    t0 = time.ticks_ms()
    dtr.value(0)
    while time.ticks_diff(time.ticks_ms(), t0) < 10000:
        m.u.write("AT\r")
        buf, _ = m.wait_for((b"OK\r\n",), 50)
        if b"OK" in buf:
            return time.ticks_diff(time.ticks_ms(), t0)
    return None


def body(m):
    raw = m.run(2) + mdm.I0_MA
    bu.info("zero, branch off, card in", "%.4f mA (JP1 open: %.4f)"
            % (raw, mdm.I0_MA))
    if not m.start():
        return
    bu.info("firmware", mdm.line(m.at("AT+QGMR"), "BG95"))
    m.phase("radio on, no SIM", 2, 30)
    ok = "OK" in m.at("AT+CFUN=0", 15000)
    bu.check("AT+CFUN=0", "OK", "OK" if ok else "-", ok)
    m.phase("CFUN=0", 5, 30)
    ok = "OK" in m.at("AT+QSCLK=1")
    bu.check("AT+QSCLK=1", "OK", "OK" if ok else "-", ok)
    dtr = Pin(8, Pin.OUT, value=1)
    m.phase("sleep: CFUN=0, DTR high", 5, 60)
    Pin(3, Pin.IN, None)
    m.phase("  the same, RTS released", 2, 20)
    Pin(3, Pin.OUT, value=0)
    ms = []
    for _ in range(WAKES):
        ms.append(wake_ms(m, dtr))
        time.sleep_ms(200)
        dtr.value(1)
        m.run(3)
    bu.check("DTR low -> OK [ms]", "<= 10000", ms, None not in ms)
    if wake_ms(m, dtr) is None:
        return
    m.at("AT+QSCLK=0")
    if not m.power_down():
        return
    for k in range(4):
        m.phase("module off, %d-%d s" % (5 * k, 5 * k + 5), 0, 5)
    m.phase("module off", 0, 20)
    m.u.deinit()
    m.u = None
    for n in (0, 3, 8):
        Pin(n, Pin.IN, None)
    m.phase("  the same, UART released", 2, 20)


m = mdm.main("t7_sleep", body)
time.sleep_ms(1000)
bu.info("branch off, after 1 s", "%.3f V, %.4f mA (raw)"
        % (bu.vbus_v(m.bus), m.run(1) + mdm.I0_MA))
