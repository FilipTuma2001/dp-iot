# t6_charge.py -- board 2A bring-up step 6: one supervised charge of the
# cell, logged every 60 s to charge_<n>.csv on the Pico flash (the charge
# curve for the thesis, item 5). USB in J2, JP2-JP5 closed, SW1 on, the NTC
# in J4, JP1 open, no card. The BQ24075 charges on its own; this script only
# watches it (SLUS810 9.3.5.7: CHG low = charging, high = done, blinking
# 2 Hz = safety timer fault) and stops the charge (CHG_DIS = CE high) above
# V_STOP or after T_MAX_S. The micro-USB may be unplugged while it runs.
# LED STAT: off = charging, on = done, blinking = look at the board.
# import t6_charge
import os
import time

from machine import ADC, Pin

import bu

PERIOD_S = 60
V_DONE = 4.10                # CHG high above this = the charge is done
V_STOP = 4.25                # the BQ24075 regulates 4.2 V, DW01A trips 4.30 V
T_MAX_S = 10 * 3600          # R42 68k: the safety timer is 6.8 / 9.1 / 11.3 h
REST_N = 30                  # samples after the end (the cell relaxing)


def raw():
    a = ADC(Pin(28))         # the Pin: ADC(2) leaves its pull-down on
    time.sleep_ms(200)       # C3 100n over 235k: tau 23.5 ms
    s = 0
    for _ in range(64):
        s += a.read_u16()
        time.sleep_ms(2)
    return s / 64 * 3.3 / 65535 * 2


def chg(pin):
    """0 = charging, 1 = done or idle, 2 = blinking (timer fault)."""
    n = 0
    for _ in range(20):
        n += pin.value()
        time.sleep_ms(50)
    return 0 if n == 0 else 1 if n == 20 else 2


def scale():
    """The ADC reference is not exactly 3.3 V: one point by the multimeter."""
    while True:
        try:
            k = float(input("VBAT by the multimeter [V]: ").replace(",", "."))
            k /= raw()
        except ValueError:
            continue
        if 0.95 <= k <= 1.05:
            return k
        print("ratio %.3f is out of 0.95-1.05, measure again" % k)


def bme(p):
    try:
        from sensors import BME280
        p["AUX_EN"].value(1)
        time.sleep_ms(10)
        return BME280(bu.i2c(), bu.BME)
    except (ImportError, OSError, RuntimeError):
        return None


def run():
    p = bu.safe()
    k = scale()
    b = bme(p)
    n = 0
    while "charge_%d.csv" % n in os.listdir():
        n += 1
    name = "charge_%d.csv" % n
    with open(name, "w") as f:
        f.write("t_s,vbat_v,chg,usb,t_c\n")
    print("logging to %s, k = %.4f, stop = Ctrl+C" % (name, k))
    t0 = time.ticks_ms()
    done = over = rest = 0
    err = ""
    while rest < REST_N:
        t = time.ticks_diff(time.ticks_ms(), t0) // 1000
        v = raw() * k
        c = chg(p["CHG_N"])
        usb = 1 - p["PGOOD_N"].value()
        try:
            tc = b.read()[0] if b else 0.0
        except OSError:
            tc = 0.0
        with open(name, "a") as f:
            f.write("%d,%.3f,%d,%d,%.1f\n" % (t, v, c, usb, tc))
        over = over + 1 if v > V_STOP else 0
        done = done + 1 if c == 1 and usb and v > V_DONE else 0
        if c == 2 and not err:
            err = "CHG blinks: safety timer"
        if (over >= 2 or t > T_MAX_S) and not p["CHG_DIS"].value():
            p["CHG_DIS"].value(1)
            err = "charge stopped: %.3f V, %d s" % (v, t)
        if done >= 3 or err:
            rest += 1
        print("%6d s  %.3f V  %s  %s  %.1f C  %s"
              % (t, v, ("charging", "idle/done", "BLINKS")[c],
                 "USB" if usb else "NO USB", tc,
                 err or ("DONE" if done >= 3 else "")))
        led = p["LED_STAT"]
        while time.ticks_diff(time.ticks_ms(), t0) < (t + PERIOD_S) * 1000:
            led.value(1 - led.value() if err or not usb
                      else 1 if done >= 3 else 0)
            time.sleep_ms(500)
    print("== t6_charge: end, %s" % (err or "charged"))


try:
    run()
except KeyboardInterrupt:
    print("== t6_charge: stopped, the BQ24075 goes on by itself")
