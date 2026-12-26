# bu.py -- shared helpers of the board 2A bring-up scripts (REPL / Thonny,
# outside the frozen build; SPEC_fw12_1 B10, docs/RUNBOOK_12.md
# "Oziveni 2A"). Copy bu.py and the t*.py you need to the Pico root and run
# one: import t0_pins. Each check prints the expected and the measured
# value and OK / FAIL; nothing is written to the flash.
# Pin map: SPEC_fw12_1 B1 (netlist hw/faze2/iot-hc.kicad_pcb). The control
# outputs are never made inputs (RP2350-E9); GP0 / GP3 / GP8 go to input
# before the modem branch is switched off (no phantom supply).
import time

from machine import I2C, Pin

OUT = {"MDM_PWR_EN": 6, "MDM_RST": 7, "MDM_DTR": 8, "MDM_P1_DRV": 15,
       "CHG_DIS": 18, "BUCK_DIS": 26, "AUX_EN": 27, "LED_STAT": 21}
IN = {"MDM_RI": 9, "MDM_LED": 10, "INA_ALERT": 12, "CHG_N": 16,
      "PGOOD_N": 17, "BUCK_PG": 19, "BTN_USER": 20}
INA = 0x40                   # A0 = A1 = GND
BME = 0x76                   # SDO = GND
SHUNT_CAL = 4096             # R22 30 mOhm, ADCRANGE 1 (SLYS021A eq. 2)
I_LSB_A = 0.04096 / 0.030 / 524288
RES = {"ok": 0, "fail": 0}
_P = {}


def check(name, want, got, ok):
    RES["ok" if ok else "fail"] += 1
    print("%-26s want %-20s got %-20s %s"
          % (name, want, got, "OK" if ok else "FAIL"))
    return ok


def info(name, got):
    print("%-26s %-25s %s" % (name, "", got))


def done(name):
    print("== %s: %d OK, %d FAIL" % (name, RES["ok"], RES["fail"]))


def safe():
    """B4 step 1: every control output low (the modem branch off, PERST#
    released, DTR low, GP15 low, charging on, the buck on, 3V3_AUX off)."""
    for name, n in OUT.items():
        _P[name] = Pin(n, Pin.OUT, value=0)
    for name, n in IN.items():
        _P[name] = Pin(n, Pin.IN, Pin.PULL_UP if name == "BTN_USER"
                       else None)
    return _P


def pin(name):
    return _P[name]


def i2c():
    return I2C(0, sda=Pin(4), scl=Pin(5), freq=100000)


def r16(bus, reg):
    b = bus.readfrom_mem(INA, reg, 2)
    return (b[0] << 8) | b[1]


def w16(bus, reg, v):
    bus.writeto_mem(INA, reg, bytes([v >> 8, v & 0xFF]))


def r20(bus, reg):
    b = bus.readfrom_mem(INA, reg, 3)
    v = (b[0] << 16) | (b[1] << 8) | b[2]
    if v & 0x800000:
        v -= 0x1000000
    return v >> 4


def ina_setup(bus):
    """CONFIG ADCRANGE 1 + RSTACC, ADC_CONFIG MODE Bh / 1052 us / AVG 4,
    SHUNT_CAL. Returns SHUNT_CAL read back."""
    w16(bus, 0x0, 0x4010)
    w16(bus, 0x0, 0x0010)
    w16(bus, 0x1, 0xBB69)
    w16(bus, 0x2, SHUNT_CAL)
    time.sleep_ms(20)
    return r16(bus, 0x2) & 0x7FFF


def current_ma(bus):
    return r20(bus, 0x7) * I_LSB_A * 1000.0


def vbus_v(bus):
    return r20(bus, 0x5) * 195.3125e-6


def branch(on):
    """The modem branch: on = GP3 / GP8 low outputs, MDM_PWR_EN high; off
    = GP0 / GP3 / GP8 inputs without a pull, then MDM_PWR_EN low."""
    if on:
        Pin(3, Pin.OUT, value=0)
        Pin(8, Pin.OUT, value=0)
        _P["MDM_PWR_EN"].value(1)
    else:
        for n in (0, 3, 8):
            Pin(n, Pin.IN, None)
        _P["MDM_PWR_EN"].value(0)
