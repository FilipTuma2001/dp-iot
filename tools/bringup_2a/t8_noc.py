# t8_noc.py -- board 2A bring-up step 8, overnight (after t8_psm): does the
# card leave PSM by itself when T3412 (1 h, TMCZ NB-IoT) runs out? The Pico
# only reads: the UART, the current, the edges of RI. Expected 3587 s after
# PSM POWER DOWN (T3412 - T3324 - 3 s of early wake-up, PSM AN 3.2.4, and
# up to 5 s of its random window). The first wake is left alone, from the
# second one on AT+CEREG? is asked once. No wake in WAIT_S -> PERST# 550 ms
# and the next cycle. Ends after CYCLES, or by itself after 2 x no wake;
# then CPSMS=0 and the branch off. Log on the flash: t8_noc.txt (events),
# t8_noc.csv (one row a minute). Stop: Ctrl+C. import t8_noc
import time

from machine import ADC, Pin

import bu
import mnet

CYCLES = 6
WAIT_S = 4500                # T3412 + 15 min
DROP_MA = 8                  # over the floor = awake
VBAT_K = 0.9864              # t6, 24. 12. 2026
RI = [0]


def ri_edge(_p):
    RI[0] += 1


def say(m, s):
    s = "%8.1f s  %s" % (m.since(), s)
    print(s)
    try:
        with open("t8_noc.txt", "a") as f:
            f.write(s + "\n")
    except OSError:
        pass


def vbat(adc):
    return sum(adc.read_u16() for _ in range(16)) / 16 * 3.3 * 2 \
        / 65535 * VBAT_K


def minute(m, adc):
    ma, _, s = m.charge()
    with open("t8_noc.csv", "a") as f:
        f.write("%.0f,%.3f,%.1f,%d,%.3f\n"
                % (m.since(), ma, m.i_max, RI[0], vbat(adc)))
    m.reset()


def sleep_until_wake(m, adc, floor):
    """Read only. -> (why, first line, asleep s) or (None, None, s)."""
    t, high = time.ticks_ms(), 0
    m.reset()
    while m.since(t) < WAIT_S:
        for x in m.poll():
            return "urc", x, m.since(t)
        high = high + 1 if m.last > floor + DROP_MA else 0
        if high >= 10:
            return "current", "%.1f mA" % m.last, m.since(t)
        if m.since(m.tq) >= 60:
            minute(m, adc)
        time.sleep_ms(6)
    return None, None, m.since(t)


def awake(m, ask):
    """From the wake to PSM POWER DOWN. -> True = asleep again."""
    m.reset()
    t = time.ticks_ms()
    if ask:
        m.wait_line(("RDY",), 5)
        m.wait_line(("APP RDY",), 2)
        say(m, "CEREG? %s" % m.ask("AT+CEREG?", "+CEREG:"))
    x, _ = m.wait_line(("PSM POWER DOWN",), 180)
    _, mj, _ = m.charge()
    say(m, "%s after %.1f s, %.2f J, max %.0f mA, RI %d"
        % (x or "!! NO PSM", m.since(t), mj / 1000, m.i_max, RI[0]))
    return x is not None


def body(m):
    adc = ADC(Pin(28))
    time.sleep_ms(200)
    Pin(9, Pin.IN, None).irq(ri_edge, Pin.IRQ_FALLING)
    with open("t8_noc.csv", "w") as f:
        f.write("t_s,i_ma,i_max_ma,ri,vbat_v\n")
    say(m, "== start, VBAT %.3f V" % vbat(adc))
    if not m.start() or not m.sim():
        return
    if not m.psm_version():
        m.power_down()
        m.off()
        time.sleep_ms(2000)
        if not m.start() or not m.sim():
            return
    m.setup()
    if not m.arm():
        say(m, "!! no PSM, the end")
        m.finish()
        return
    t_sleep = time.ticks_ms()
    none = own = 0
    for k in range(CYCLES):
        m.idle(5)
        m.reset()
        m.idle(20)
        floor = m.charge()[0]
        say(m, "cycle %d: floor %.3f mA" % (k + 1, floor))
        RI[0] = 0
        why, x, _ = sleep_until_wake(m, adc, floor)
        s = m.since(t_sleep)
        if why:
            none, own = 0, own + 1
            say(m, "WAKE by %s (%s), %.1f s after PSM POWER DOWN"
                % (why, mnet.hide(x), s))
        else:
            none += 1
            say(m, "!! NO WAKE in %.0f s -> PERST#" % s)
            if none == 2:
                break
            m.perst()
        if not awake(m, k > 0):
            break
        t_sleep = time.ticks_ms()
    say(m, "== end: %d wakes, VBAT %.3f V" % (own, vbat(adc)))
    bu.check("woke by itself", ">= 1", own, own > 0)
    m.finish()


mnet.main("t8_noc", body)
