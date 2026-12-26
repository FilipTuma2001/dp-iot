# t11_pico.py -- board 2A: what the Pico and the board draw from the cell
# without the modem (the branch stays off). An ammeter in JP5 (I_BAT), J2
# free, and after the start the micro-USB of the Pico OUT: with it in, the
# PC feeds the Pico through VBUS and the cell shows nothing. No REPL then,
# so LED_STAT blinks the number of the step (1 to 6) and each step lasts
# STEP_S; a 3 s flash is the end. The steps go to t11_pico.txt with VBAT.
# In the light sleep USB is off: after the end switch SW1 off and on before
# Thonny is used again. import t11_pico
import time

import machine
from machine import ADC, Pin

import bu

LEAD_S = 30                  # to pull the micro-USB out
STEP_S = 40
ADV_US = 500000              # the advertising interval of ble_log.py
VBAT_K = 0.9864              # t6, 24. 12. 2026
F0 = 150_000_000

p = bu.safe()                # the modem branch, 3V3_AUX off; the buck on
led, buck = p["LED_STAT"], p["BUCK_DIS"]
adc = ADC(Pin(28))
ble = [None]


def vbat():
    return sum(adc.read_u16() for _ in range(16)) / 16 * 3.3 * 2 \
        / 65535 * VBAT_K


def blink(n):
    for _ in range(n):
        led.value(1)
        time.sleep_ms(150)
        led.value(0)
        time.sleep_ms(350)


def awake():
    t = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t) < STEP_S * 1000:
        time.sleep_ms(10)


def sleep():
    machine.lightsleep(STEP_S * 1000)


def slow():
    machine.freq(48_000_000)
    awake()
    machine.freq(F0)


def no_buck():
    buck.value(1)                # its own 54 uA (TPS63070 7.5)
    sleep()
    buck.value(0)
    time.sleep_ms(100)


def adv():
    import bluetooth
    ble[0] = bluetooth.BLE()
    ble[0].active(True)
    ble[0].gap_advertise(ADV_US, adv_data=b"\x02\x01\x06")
    awake()


def adv_off():
    ble[0].gap_advertise(None)
    ble[0].active(False)
    awake()


STEPS = (("awake 150 MHz no radio", awake),
         ("awake 48 MHz", slow),
         ("light sleep", sleep),
         ("light sleep + the buck off", no_buck),
         ("awake + BLE advertising", adv),
         ("awake + BLE off again", adv_off))

print("Pull the micro-USB of the Pico out now, %d s. Then read the "
      "ammeter in each step:" % LEAD_S)
for n, (name, _f) in enumerate(STEPS):
    print("  %d blinks: %s" % (n + 1, name))
with open("t11_pico.txt", "w") as f:
    f.write("t_s,step,what,vbat_v\n")
time.sleep_ms(LEAD_S * 1000)
t0 = time.ticks_ms()
for n, (name, fn) in enumerate(STEPS):
    v = vbat()
    with open("t11_pico.txt", "a") as f:
        f.write("%d,%d,%s,%.3f\n" % (time.ticks_diff(time.ticks_ms(), t0)
                                     // 1000, n + 1, name, v))
    blink(n + 1)
    try:
        fn()
    except Exception as e:                # one step must not end the rest
        with open("t11_pico.txt", "a") as f:
            f.write("  failed: %r\n" % e)
led.value(1)
time.sleep_ms(3000)
led.value(0)
