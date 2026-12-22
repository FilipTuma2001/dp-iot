# board.py -- the board profile: pins, buses, I2C addresses, board power.
# The ONLY place with bus numbers, pin numbers and I2C addresses.
#   devkit  Pico 2 WH + Waveshare BG95-M3 Zero + INA219 + BME280 on a
#           breadboard (CLAUDE.md wiring table) -- unchanged since FW 12.0
#   2A      the own board (SPEC_fw12_1 B1, netlist hw/faze2/iot-hc.kicad_pcb):
#           TPS63070 buck-boost (BUCK_PG), 3V3_AUX (BME280), TPS22975 modem
#           branch (MDM_PWR_EN), PERST# of the Mini PCIe card, INA228 on the
#           3.3 V modem branch, BQ24075 charger (read only), LED, button
# config.BOARD selects it (a local config.py without BOARD = devkit).
# PWRKEY and the button keep their pins in config.py (PWRKEY_PIN,
# BUTTON_PIN: the local copy on the Pico may switch them off with None).
# RP2350-E9: the 2A control outputs (GP6, 7, 15, 18, 26, 27) are never
# made inputs; only GP0 / GP3 / GP8 go to input before the modem branch is
# switched off (no phantom supply through them, PREHLED_2A kap. 1.7).
# Does not: decide when the modem is powered (mdm_pwr2a), pulse PWRKEY
# (mdm_power), talk to the chips (sensors.py), write flash, release PWRKEY
# at reset (boot.py, pitfall 73).
# Public: BOARD, MODEM_POWER, uart(), i2c(), meter(), bme(), pwrkey_pin(),
#   button(); 2A (no-ops / None on the dev kit): start(), boot_seq(),
#   buck(on), power_aux(on), power_modem(on), modem_on_at(), perst(on),
#   ri(), led_wwan(), meter_vbus(), battery(), led(on), blink(n), led_tick().
# Called by: at (UART), mdm_power (PWRKEY), mdm_pwr2a (branch, PERST#,
#   boot_seq), app (I2C chips, button, LED tick), ble_cmd (blink), mode_a
#   (battery, ops.board).
import time

from machine import I2C, Pin, UART

import config as cfg
from sensors import BME280, INA219, INA228, NoMeter

BOARD = getattr(cfg, "BOARD", "devkit")

PROFILES = {
    "devkit": {
        # UART0: GP0 TX -> Zero pin 29 (UART4_RXD), GP1 RX <- Zero pin 7
        # (UART4_TXD) -- the AT port is UART4 (pitfall 1).
        # id, tx, rx, baud, timeout ms, rx = tx buffer B (pitfall 6)
        "uart": (0, 0, 1, 115200, 300, 2048),
        # I2C0: GP4 SDA, GP5 SCL, 100 kHz (400 kHz fails on the breadboard)
        "i2c": (0, 4, 5, 100000),
        # INA219: address, CONFIG (16 V FSR, PGA/8, 12 bit, continuous),
        # CALIBRATION 4096 = 0.04096 / (100 uA LSB x 0.1 ohm shunt) --
        # sensors.INA219.LSB_I is that 100 uA
        "ina219": (0x40, 0x199F, 4096),
        "bme280": 0x76,
        "modem_power": "pwrkey",
    },
    "2A": {
        # UART0: GP0 TX -> card pin 11 (UART_RX), GP1 RX <- pin 13; CTS /
        # RTS (GP2 / GP3) not used, GP3 held low
        "uart": (0, 0, 1, 115200, 300, 2048),
        "i2c": (0, 4, 5, 100000),
        # INA228 A0 = A1 = GND; R22 30 mOhm, ADCRANGE 1: 40.96 mV / 30 mOhm
        "ina228": (0x40, 0.030, 0.04096 / 0.030),
        "bme280": 0x76,                  # SDO = GND
        "modem_power": "switch",
        # outputs, safe level first (B4 step 1)
        "out": {"pwr_en": 6, "rst": 7, "dtr": 8, "p1": 15, "chg_dis": 18,
                "buck_dis": 26, "aux": 27, "led": 21},
        "rts": 3,
        "tx": 0,
        # inputs
        "in": {"ri": 9, "led_wwan": 10, "chg_n": 16, "pgood_n": 17,
               "buck_pg": 19},
        "adc_vbat": (28, 2.0),           # GP28 = ADC2, divider 470k / 470k
        "buck_pg_ms": 500,               # B4 step 2
        "aux_ms": 10,                    # B4 step 3: BME280 after its POR
        "i0_n": 10,                      # B4 step 4: current zero samples
    },
}

P = PROFILES[BOARD] if BOARD in PROFILES else PROFILES["devkit"]
MODEM_POWER = P["modem_power"]   # "pwrkey" (dev kit) / "switch" (2A)
_BUS = [None]            # one I2C bus for both chips
_PINS = {}               # 2A: name -> Pin (outputs and inputs)
_ST = {"started": False, "seq": None, "on_at": None, "ina": None,
       "led": None}


def _pin(name):
    return _PINS.get(name)


def start():
    """Board 2A, B4 steps 1-3, once per boot: outputs to the safe level,
    BUCK_PG within buck_pg_ms (else boot_seq err "buck": the modem is not
    powered), 3V3_AUX on and its settle time. The dev kit: nothing (None).
    Returns the boot_seq dict so far."""
    if "out" not in P:
        return None
    if _ST["started"]:
        return _ST["seq"]
    _ST["started"] = True
    seq = _ST["seq"] = {"board": BOARD}
    for name, n in P["out"].items():
        _PINS[name] = Pin(n, Pin.OUT, value=0)
    for name, n in P["in"].items():
        _PINS[name] = Pin(n, Pin.IN)
    t0 = time.ticks_ms()
    while _pin("buck_pg").value() != 1:
        if time.ticks_diff(time.ticks_ms(), t0) >= P["buck_pg_ms"]:
            seq["err"] = "buck"
            break
        time.sleep_ms(10)
    seq["t_buck_ms"] = time.ticks_diff(time.ticks_ms(), t0)
    power_aux(True)
    return seq


def boot_seq():
    """The start sequence of board 2A (B4) -> its dict, None on the kit."""
    return _ST["seq"]


def buck(on):
    """TPS63070 enabled (BUCK_DIS low) -- 12.1 keeps it on."""
    if _pin("buck_dis") is not None:
        _pin("buck_dis").value(0 if on else 1)


def power_aux(on):
    """3V3_AUX (the VDD of the BME280): after every switch-on the BME280
    starts again (POR) -- the caller re-creates it."""
    p = _pin("aux")
    if p is None:
        return
    p.value(1 if on else 0)
    if on:
        time.sleep_ms(P["aux_ms"])


def power_modem(on):
    """The modem branch (TPS22975). On: GP3 / GP8 driven low, then
    MDM_PWR_EN high (the caller re-creates the UART on GP0 / GP1). Off:
    GP0, GP3, GP8 to input without a pull first, then MDM_PWR_EN low."""
    p = _pin("pwr_en")
    if p is None:
        return
    if on:
        Pin(P["rts"], Pin.OUT, value=0)
        Pin(P["out"]["dtr"], Pin.OUT, value=0)
        p.value(1)
        _ST["on_at"] = time.ticks_ms()
    else:
        for n in (P["tx"], P["rts"], P["out"]["dtr"]):
            Pin(n, Pin.IN, pull=None)
        p.value(0)
        _ST["on_at"] = None


def modem_on_at():
    """ticks_ms of the last switch-on of the branch, None while off."""
    return _ST["on_at"]


def perst(on):
    """PERST# of the card: on = pulled low (GP7 high through the FET)."""
    if _pin("rst") is not None:
        _pin("rst").value(1 if on else 0)


def ri():
    """RI of the card (GP9), None on the kit."""
    p = _pin("ri")
    return None if p is None else p.value()


def led_wwan():
    """LED_WWAN# (GP10): 0 = registered with ledmode 1; None on the kit."""
    p = _pin("led_wwan")
    return None if p is None else p.value()


class _NoUART:
    """Board 2A without BUCK_PG: no UART on GP0 (no phantom supply into an
    unpowered card) -- writes go nowhere, nothing comes back."""

    def write(self, b):
        return len(b)

    def read(self, n=None):
        return None

    def any(self):
        return 0

    def deinit(self):
        pass


def uart():
    """The UART of the modem AT port. Board 2A: the branch goes on with
    its UART (B4 step 5), never the UART alone."""
    n, tx, rx, baud, tmo, buf = P["uart"]
    if "out" in P:
        seq = start()
        if seq.get("err"):
            return _NoUART()
        if _ST["on_at"] is None:
            power_modem(True)
    return UART(n, baudrate=baud, tx=Pin(tx), rx=Pin(rx), timeout=tmo,
                rxbuf=buf, txbuf=buf)


def i2c():
    """The sensor bus (created once)."""
    if _BUS[0] is None:
        n, sda, scl, hz = P["i2c"]
        _BUS[0] = I2C(n, sda=Pin(sda), scl=Pin(scl), freq=hz)
    return _BUS[0]


def meter():
    """The current meter. Dev kit: INA219. Board 2A: INA228 (B2): its ID,
    SHUNT_CAL read back, ENERGY cleared, and the zero of the current with
    the modem branch still off (B4 step 4, boot_seq i0_ma); a failed check
    -> boot_seq ina "bad_id" / "no_cal" and NoMeter / the chip as it is."""
    if "ina228" not in P:
        addr, conf, cal = P["ina219"]
        return INA219(i2c(), addr, conf, cal)
    seq = start()
    addr, r, imax = P["ina228"]
    try:
        m = INA228(i2c(), addr, r, imax)
    except (RuntimeError, OSError) as e:
        seq["ina"] = "bad_id" if isinstance(e, RuntimeError) else "no_i2c"
        return NoMeter()
    seq["ina"] = "ok" if m.cal_ok else "no_cal"
    _ST["ina"] = m
    if _ST["on_at"] is None:
        s = 0.0
        for _ in range(P["i0_n"]):
            s += m.current()
            time.sleep_ms(2)
        seq["i0_ma"] = round(s / P["i0_n"] * 1000.0, 4)
    return m


def meter_vbus():
    """VBUS of the INA228 = the modem branch voltage (2A), else None."""
    m = _ST["ina"]
    return None if m is None else round(m.vbus(), 3)


def bme():
    """The weather sensor (BME280); on 2A after 3V3_AUX is on."""
    start()
    return BME280(i2c(), P["bme280"])


def battery():
    """Board 2A, read only (B6): {"v": VBAT from ADC2 x 2, "chg": charging,
    "usb": powered from USB}. CHG_N low without PGOOD_N low is not
    charging (SLUS810 9.3.5.7). None on the dev kit."""
    if "adc_vbat" not in P:
        return None
    from machine import ADC
    n, k = P["adc_vbat"]
    v = ADC(n).read_u16() * 3.3 / 65535 * k
    usb = _pin("pgood_n").value() == 0
    return {"v": round(v, 3), "chg": usb and _pin("chg_n").value() == 0,
            "usb": usb}


def led(on):
    """LED_STAT (GP21) on 2A; the dev kit has none."""
    if _pin("led") is not None:
        _pin("led").value(1 if on else 0)


def blink(n, ms=30):
    """n flashes of ms (B7), run by led_tick() -- never a sleep here."""
    if _pin("led") is None or n <= 0:
        return
    _ST["led"] = [n * 2, ms, time.ticks_ms()]
    led(True)


def led_tick():
    """Advance a blink() pattern (from the service tick)."""
    st = _ST["led"]
    if st is None:
        return
    if time.ticks_diff(time.ticks_ms(), st[2]) < st[1]:
        return
    st[0] -= 1
    st[2] = time.ticks_ms()
    if st[0] <= 0:
        led(False)
        _ST["led"] = None
    else:
        led(st[0] % 2 == 0)


def pwrkey_pin():
    """PWRKEY as an open drain released high; pull=None is mandatory: the
    RP2350 pad pull-down would hold PWRKEY low (pitfall 73). Board 2A has
    no PWRKEY (card pin 1 is WAKE#, GP15 stays low)."""
    if MODEM_POWER != "pwrkey":
        raise RuntimeError("no PWRKEY on board %s" % BOARD)
    return Pin(cfg.PWRKEY_PIN, Pin.OPEN_DRAIN, value=1, pull=None)


def button():
    """The user button (to GND, internal pull-up)."""
    return Pin(cfg.BUTTON_PIN, Pin.IN, Pin.PULL_UP)
