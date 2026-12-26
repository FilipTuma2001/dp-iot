# t5_bat.py -- board 2A bring-up step 5: VBAT through ADC2 (GP28, divider
# 470k / 470k, x 2), CHG_N and PGOOD_N with USB and without (BQ24075,
# SLUS810 9.3.5.7: CHG_N low without PGOOD_N low is not charging). Asks to
# unplug USB in the middle -- the board then runs from the battery.
# import t5_bat
import time

from machine import ADC, Pin

import bu


def vbat():
    a = ADC(Pin(28))              # the Pin: ADC(2) leaves its pull-down on
    time.sleep_ms(200)       # C3 100n over 235k: tau 23.5 ms
    s = 0
    for _ in range(16):
        s += a.read_u16()
        time.sleep_ms(2)
    return s / 16 * 3.3 / 65535 * 2


p = bu.safe()
v = vbat()
bu.check("VBAT (USB in)", "3.0-4.25 V", "%.3f V" % v, 3.0 <= v <= 4.25)
bu.check("PGOOD_N (USB in)", 0, p["PGOOD_N"].value(),
         p["PGOOD_N"].value() == 0)
bu.info("CHG_N (USB in)", "%d (0 = charging)" % p["CHG_N"].value())
input("Unplug USB (the battery stays), then Enter: ")
v = vbat()
bu.check("VBAT (battery)", "3.0-4.25 V", "%.3f V" % v, 3.0 <= v <= 4.25)
bu.check("PGOOD_N (no USB)", 1, p["PGOOD_N"].value(),
         p["PGOOD_N"].value() == 1)
bu.info("CHG_N (no USB)", "%d (not charging whatever it is)"
        % p["CHG_N"].value())
input("Plug USB back, then Enter: ")
bu.done("t5_bat")
