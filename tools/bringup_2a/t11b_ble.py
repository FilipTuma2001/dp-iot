# t11b_ble.py -- board 2A: the Pico and the board in the light sleep when
# it STARTED FROM THE CELL, and what the BLE chip (CYW43) costs.
# Why a start without USB: MicroPython 1.28 keeps the USB clock and its PLL
# running in machine.lightsleep() while tud_mounted() is true
# (ports/rp2/modmachine.c), and TinyUSB on this chip never sees the cable
# pulled out (dcd_rp2040.c, FORCE_VBUS_DETECT 1). t11_pico started on USB,
# so its 6.5 mA in the sleep may hold the USB block too.
# The wiring of t11_pico: an ammeter in JP5 (I_BAT), J2 free, the modem
# branch off. In the REPL:
#     import t11b_ble
#     t11b_ble.arm()
# then the micro-USB OUT, SW1 off, 5 s, SW1 on. The steps start by
# themselves (once: main.py deletes itself). LED_STAT blinks the number of
# the step at its start, each lasts STEP_S, a 3 s light is the end. After
# it the micro-USB back in; if Thonny does not connect, SW1 off and on.
# t11b_ble.txt has a "start" and a "done" row of every step: a step without
# "done" is where it hung.
import time

import machine

import bu

STEP_S = 30
ADV_US = 500000              # the advertising interval of ble_log.py
FILE = "t11b_ble.txt"
MAIN = "import os\nos.remove('main.py')\nimport t11b_ble\nt11b_ble.run()\n"
ble = [None]
bus = [None]


def awake():
    t = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t) < STEP_S * 1000:
        time.sleep_ms(10)


def sleep():
    """The naps are counted: 1 = slept through, many = something wakes it."""
    t, n = time.ticks_ms(), 0
    while n < 10000:
        left = STEP_S * 1000 - time.ticks_diff(time.ticks_ms(), t)
        if left < 5:
            break
        machine.lightsleep(left)
        n += 1
    return "naps %d" % n


def sleep_ina_off():
    bu.w16(bus[0], 0x1, 0x0B69)  # ADC_CONFIG MODE 0h = shutdown
    r = sleep()
    bu.w16(bus[0], 0x1, 0xBB69)
    return r


def adv():
    import bluetooth
    t = time.ticks_ms()
    ble[0] = bluetooth.BLE()
    ble[0].active(True)
    ble[0].gap_advertise(ADV_US, adv_data=b"\x02\x01\x06")
    ms = time.ticks_diff(time.ticks_ms(), t)
    awake()
    return "up in %d ms" % ms


def ble_inactive():
    t = time.ticks_ms()
    ble[0].gap_advertise(None)
    ble[0].active(False)
    ms = time.ticks_diff(time.ticks_ms(), t)
    awake()
    return "off in %d ms" % ms


def chip_off():
    """WL_ON low: the whole CYW43 off, not only its radio."""
    import network
    network.WLAN(network.STA_IF).deinit()
    awake()


STEPS = (("light sleep", sleep),
         ("light sleep + INA228 shut down", sleep_ina_off),
         ("awake no radio", awake),
         ("awake + BLE advertising", adv),
         ("awake + BLE active(False)", ble_inactive),
         ("awake + CYW43 deinit", chip_off),
         ("light sleep after it", sleep),
         ("BLE advertising again", adv))


def arm():
    with open("main.py", "w") as f:
        f.write(MAIN)
    print("Armed. Micro-USB out, SW1 off, 5 s, SW1 on. The steps:")
    for n, (name, _f) in enumerate(STEPS):
        print("  %d blinks: %s" % (n + 1, name))


def row(text):
    with open(FILE, "a") as f:
        f.write(text + "\n")


def run():
    p = bu.safe()                # the modem branch, 3V3_AUX off; buck on
    led = p["LED_STAT"]
    with open(FILE, "w") as f:
        f.write("t_s,step,what,state\n")
    try:
        bus[0] = bu.i2c()
        bu.ina_setup(bus[0])     # measuring, as in the firmware
    except Exception as e:
        row("INA228: %r" % e)
    t0 = time.ticks_ms()
    for n, (name, fn) in enumerate(STEPS):
        head = "%d,%d,%s," % (time.ticks_diff(time.ticks_ms(), t0) // 1000,
                              n + 1, name)
        row(head + "start")
        for _ in range(n + 1):
            led.value(1)
            time.sleep_ms(200)
            led.value(0)
            time.sleep_ms(400)
        try:
            row(head + "done " + (fn() or ""))
        except Exception as e:            # one step must not end the rest
            row(head + "failed %r" % e)
    led.value(1)
    time.sleep_ms(3000)
    led.value(0)
