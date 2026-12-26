# t3b_pin1.py -- board 2A: is pin 1 of the card WAKE# or PWRKEY? The
# voltage does not tell: 1.425 V (25. 12. 2026) fits PWRKEY (1.5 V, BG95 HD
# tab. 8) and also an open collector whose base sits at 1.8 V. TP4 to GND
# for about 1 s does: PWRKEY low for 650-1500 ms turns the module off, 2-3.8 s
# resets it (BG95 HD 3.6.2 / 3.7); a WAKE# output does not care. Both are
# allowed for the pin. import t3b_pin1
import time

import bu
import mdm

LISTEN_S = 30


def body(m):
    if not m.start():
        return
    on = m.run(3)
    m.u.read()
    print("-- NOW: TP4 (WAKE) to GND (TP10 / TP12) for about 1 s, once.")
    print("-- listening for %d s" % LISTEN_S)
    t0 = time.ticks_ms()
    buf, low = b"", None
    for k in range(LISTEN_S):
        i = m.run(1)
        d = m.u.read()
        if d:
            buf += d
            print("   %2d s  UART: %s" % (k + 1, mdm.text(d).split()))
        if low is None and i < on / 3:
            low = k + 1
            print("   %2d s  the current fell to %.2f mA" % (low, i))
        if low and k + 1 >= low + 5:
            break
    hit = b"POWER" in buf or b"RDY" in buf or low is not None
    bu.info("pin 1", "PWRKEY (the module reacted)" if hit
            else "WAKE# (no reaction)")
    bu.info("current before / last s", "%.2f / %.2f mA" % (on, m.mean()))
    alive = "OK" in m.at("AT")
    bu.info("AT at the end", "OK" if alive else "silent")
    if alive:
        m.power_down()
        time.sleep_ms(1000)


mdm.main("t3b_pin1", body)
