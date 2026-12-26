# t3c_perst.py -- board 2A: does PERST# of the card turn a module that is off
# on again? RESET_N is wired to PWRKEY inside the BG95 (HD V1.3, 3.7),
# so a 550 ms PERST# should act as PWRKEY (500-1000 ms = on). If it
# does, it is the candidate for the wake from PSM (t8, needs a SIM). The
# Mini PCIe HD 3.7.3 only knows the reset, 2-3.8 s. Off by AT+QPOWD=1, 10 s
# of quiet (an RDY here = the card starts by itself), then PERST# low for
# 550, 800 ms and the 2.5 s reset until RDY comes. import t3c_perst
import time

import bu
import mdm

PULSES_MS = (550, 800, 2500)


def body(m):
    if not m.start():
        return
    if not m.power_down():
        return
    buf, t = m.wait_for((b"RDY",), 10000)
    if not bu.check("10 s after POWERED DOWN", "no RDY",
                    "RDY %d ms" % t if b"RDY" in buf else "no RDY",
                    b"RDY" not in buf):
        return
    bu.info("module off", "%.2f mA" % m.run(2))
    for ms in PULSES_MS:
        m.u.read()
        m.p["MDM_RST"].value(1)          # Q1 pulls PERST# low
        t0 = time.ticks_ms()
        time.sleep_ms(ms)
        m.p["MDM_RST"].value(0)
        ms = time.ticks_diff(time.ticks_ms(), t0)
        buf, t = m.wait_for((b"RDY",), 10000)
        hit = b"RDY" in buf
        bu.info("PERST# low %d ms" % ms, "RDY %d ms after the pulse" % t
                if hit else "no RDY in 10 s, %.2f mA" % m.run(2))
        if hit:
            m.wait_for((b"APP RDY",), 3000, buf)
            bu.check("AT after PERST#", "OK", mdm.line(m.at("AT"), "OK"),
                     "OK" in m.at("AT"))
            m.power_down()
            time.sleep_ms(1000)
            return


mdm.main("t3c_perst", body)
