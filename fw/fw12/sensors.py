# sensors.py -- the drivers of the BME280, the INA219 and the INA228 (I2C).
# Role: BME280 forced mode, oversampling x1 (temperature, pressure,
#   humidity); INA219 continuous, its configuration and calibration given
#   by the board (board.py): bus voltage and current; INA228 (board 2A,
#   SLYS021A): the same interface plus its ENERGY register.
# Does not: know addresses or pins (board.py), integrate energy (meter.py).
# Public: BME280(i2c, addr), INA219(i2c, addr, config, cal),
#   INA228(i2c, addr, r_shunt, i_max), ina228_cal(), NoMeter.
# Called by: board (meter(), bme()).
import struct
import time


class BME280:
    """Forced mode, oversampling x1 (profil weather monitoring)."""

    def __init__(self, i2c, addr):
        self.i2c = i2c
        self.addr = addr
        if i2c.readfrom_mem(addr, 0xD0, 1)[0] != 0x60:
            raise RuntimeError("BME280 not found")
        c = i2c.readfrom_mem(addr, 0x88, 26)
        (self.T1, self.T2, self.T3, self.P1, self.P2, self.P3, self.P4,
         self.P5, self.P6, self.P7, self.P8, self.P9, _, self.H1) = \
            struct.unpack('<HhhHhhhhhhhhBB', c)
        c = i2c.readfrom_mem(addr, 0xE1, 7)
        self.H2, self.H3 = struct.unpack('<hB', c[0:3])
        self.H4 = (c[3] << 4) | (c[4] & 0x0F)
        self.H5 = (c[5] << 4) | (c[4] >> 4)
        if self.H4 > 2047:
            self.H4 -= 4096
        if self.H5 > 2047:
            self.H5 -= 4096
        self.H6 = struct.unpack('<b', c[6:7])[0]
        i2c.writeto_mem(addr, 0xF2, b'\x01')

    def read(self):
        self.i2c.writeto_mem(self.addr, 0xF4, b'\x25')
        time.sleep_ms(10)
        d = self.i2c.readfrom_mem(self.addr, 0xF7, 8)
        adc_p = (d[0] << 12) | (d[1] << 4) | (d[2] >> 4)
        adc_t = (d[3] << 12) | (d[4] << 4) | (d[5] >> 4)
        adc_h = (d[6] << 8) | d[7]
        v1 = (adc_t / 16384.0 - self.T1 / 1024.0) * self.T2
        v2 = ((adc_t / 131072.0 - self.T1 / 8192.0) ** 2) * self.T3
        t_fine = v1 + v2
        temp = t_fine / 5120.0
        v1 = t_fine / 2.0 - 64000.0
        v2 = v1 * v1 * self.P6 / 32768.0 + v1 * self.P5 * 2.0
        v2 = v2 / 4.0 + self.P4 * 65536.0
        v1 = (self.P3 * v1 * v1 / 524288.0 + self.P2 * v1) / 524288.0
        v1 = (1.0 + v1 / 32768.0) * self.P1
        press = 0.0
        if v1 != 0.0:
            press = 1048576.0 - adc_p
            press = (press - v2 / 4096.0) * 6250.0 / v1
            press += (self.P9 * press * press / 2147483648.0 +
                      press * self.P8 / 32768.0 + self.P7) / 16.0
        h = t_fine - 76800.0
        h = ((adc_h - (self.H4 * 64.0 + self.H5 / 16384.0 * h)) *
             (self.H2 / 65536.0 * (1.0 + self.H6 / 67108864.0 * h *
              (1.0 + self.H3 / 67108864.0 * h))))
        h = h * (1.0 - self.H1 * h / 524288.0)
        return temp, press / 100.0, max(0.0, min(100.0, h))


class INA219:
    """Continuous mode, Cal=4096 (LSB 100 uA), PGA/8, 16 V FSR."""
    LSB_I = 100e-6

    def __init__(self, i2c, addr, config, cal):
        self.i2c = i2c
        self.addr = addr
        self._w16(0, config)
        self._w16(5, cal)           # calibration is lost at every power-on

    def _w16(self, reg, val):
        self.i2c.writeto_mem(self.addr, reg, struct.pack('>H', val))

    def _r16(self, reg, signed=False):
        return struct.unpack('>h' if signed else '>H',
                             self.i2c.readfrom_mem(self.addr, reg, 2))[0]

    def vbus(self):
        return (self._r16(2) >> 3) * 0.004

    def current(self):
        return self._r16(4, True) * self.LSB_I


def ina228_cal(i_max, r_shunt, adcrange=1):
    """CURRENT_LSB = i_max / 2^19 (SLYS021A eq. 3) and SHUNT_CAL =
    13107.2e6 x CURRENT_LSB x R (eq. 2), x4 for ADCRANGE = 1. -> (lsb A,
    cal). The example of 8.2.2.3 (10 A, 16.2 mOhm, ADCRANGE 0) -> 4050."""
    lsb = i_max / 524288.0
    cal = 13107.2e6 * lsb * r_shunt * (4 if adcrange else 1)
    return lsb, int(cal + 0.5)


class INA228:
    """SLYS021A. ADCRANGE = 1 (+-40.96 mV, CONFIG bit 4, 7.6.1.1),
    continuous shunt + bus (ADC_CONFIG MODE Bh, 1052 us, average 4,
    7.6.1.2; ENERGY only accumulates in a continuous mode, 7.3.2).
    SHUNT_CAL after every power-on of the chip, read back (8.2.2.3);
    RSTACC (CONFIG bit 14) clears ENERGY / CHARGE. Interface of INA219:
    current() [A], vbus() [V]; plus energy_mj() (ENERGY, eq. 6) and
    energy_delta_mj() (since the last call, the low 32 bits of ENERGY
    modulo 2^32: no long integer at 10 Hz)."""
    MFR_ID = 0x5449            # MANUFACTURER_ID 3Eh = "TI" (7.6.1.19)
    DIE_ID = 0x228             # DEVICE_ID 3Fh bits 15-4 (7.6.1.20)
    CONFIG = 0x0010            # ADCRANGE = 1
    RSTACC = 0x4000
    ADC_CONFIG = 0xBB69        # MODE Bh, VBUSCT 5, VSHCT 5, VTCT 5, AVG 1
    VBUS_LSB = 195.3125e-6     # V (7.6.1.6)
    VSHUNT_LSB = 78.125e-9     # V at ADCRANGE = 1 (7.6.1.5)

    def __init__(self, i2c, addr, r_shunt, i_max):
        self.i2c = i2c
        self.addr = addr
        self.lsb, self.cal = ina228_cal(i_max, r_shunt, 1)
        # Energy [J] = 16 x 3.2 x CURRENT_LSB x ENERGY (eq. 6), in mJ
        self.e_lsb_mj = 16 * 3.2 * self.lsb * 1000.0
        mfr = self._r16(0x3E)
        self.dev_id = self._r16(0x3F)
        if mfr != self.MFR_ID or (self.dev_id >> 4) != self.DIE_ID:
            raise RuntimeError("INA228 bad id %04X %04X" % (mfr, self.dev_id))
        self._e = None
        self.cal_ok = self.setup()

    def setup(self):
        """Range + accumulators to 0, the ADC, SHUNT_CAL. True = SHUNT_CAL
        AND the ADCRANGE bit read back: the reset value of SHUNT_CAL is
        1000h = 4096 (7.6.1.3) -- the same number, its read alone would
        not prove the write. Bit 15 of SHUNT_CAL is reserved."""
        self._w16(0x0, self.CONFIG | self.RSTACC)
        self._w16(0x0, self.CONFIG)
        self._w16(0x1, self.ADC_CONFIG)
        self._w16(0x2, self.cal)
        self._e = None
        return (self._r16(0x2) & 0x7FFF) == self.cal and \
            (self._r16(0x0) & self.CONFIG) == self.CONFIG

    def _w16(self, reg, val):
        self.i2c.writeto_mem(self.addr, reg, struct.pack('>H', val))

    def _r16(self, reg):
        return struct.unpack('>H', self.i2c.readfrom_mem(self.addr, reg, 2))[0]

    def _r20(self, reg):
        """A 24-bit register: bits 23-4 two's complement, 3-0 reserved."""
        b = self.i2c.readfrom_mem(self.addr, reg, 3)
        v = (b[0] << 16) | (b[1] << 8) | b[2]
        if v & 0x800000:
            v -= 0x1000000
        return v >> 4

    def current(self):
        return self._r20(0x7) * self.lsb

    def vbus(self):
        return self._r20(0x5) * self.VBUS_LSB

    def vshunt(self):
        return self._r20(0x4) * self.VSHUNT_LSB

    def energy_mj(self):
        """ENERGY (9h, 40 bit unsigned) in mJ since the last RSTACC."""
        v = 0
        for x in self.i2c.readfrom_mem(self.addr, 0x9, 5):
            v = v * 256 + x
        return v * self.e_lsb_mj

    def energy_delta_mj(self):
        """mJ since the previous call (the first call: 0)."""
        b = self.i2c.readfrom_mem(self.addr, 0x9, 5)
        hi, lo = (b[1] << 8) | b[2], (b[3] << 8) | b[4]
        p = self._e
        self._e = (hi, lo)
        if p is None:
            return 0.0
        d = (hi - p[0]) * 65536 + (lo - p[1])
        if d < 0:
            d += 4294967296                 # the low 32 bits wrapped
        return d * self.e_lsb_mj


class NoMeter:
    """No current meter (a chip that failed its check): 0 A, 0 V -- the
    node keeps measuring the network; boot_seq says why."""

    def current(self):
        return 0.0

    def vbus(self):
        return 0.0
