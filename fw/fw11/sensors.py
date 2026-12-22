# sensors.py -- BME280 + INA219 (drivers verified in Phase 1, scripts 01/03)
from machine import Pin, I2C
import time
import struct


class BME280:
    """Forced mode, oversampling x1 (profil weather monitoring)."""

    def __init__(self, i2c, addr=0x76):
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

    def __init__(self, i2c, addr=0x40):
        self.i2c = i2c
        self.addr = addr
        self._w16(0, 0x199F)
        self._w16(5, 4096)          # calibration is lost at every power-on

    def _w16(self, reg, val):
        self.i2c.writeto_mem(self.addr, reg, struct.pack('>H', val))

    def _r16(self, reg, signed=False):
        return struct.unpack('>h' if signed else '>H',
                             self.i2c.readfrom_mem(self.addr, reg, 2))[0]

    def vbus(self):
        return (self._r16(2) >> 3) * 0.004

    def current(self):
        return self._r16(4, True) * self.LSB_I


class EnergyMeter:
    """Running energy integral (V*I*dt) with running sums -- no buffers."""

    def __init__(self, ina):
        self.ina = ina
        self.reset()

    def reset(self):
        self.e_mj = 0.0
        self.i_sum = 0.0
        self.i_max = 0.0
        self.n = 0
        self.v_min = None            # 11.05d D11: the lowest vbus (brown-out)
        self._last = time.ticks_ms()
        self._t0 = self._last        # window start (independent of _last)

    def sample(self):
        i_a = self.ina.current()
        now = time.ticks_ms()
        v = self.ina.vbus()
        if self.v_min is None or v < self.v_min:
            self.v_min = v
        self.e_mj += v * i_a * time.ticks_diff(now, self._last)
        self._last = now
        self.i_sum += i_a
        self.n += 1
        if i_a > self.i_max:
            self.i_max = i_a
        return i_a

    def stats(self):
        """win_s = window length e_mj belongs to; mean power e_mj/win_s
        [mW] does not depend on the cycle length."""
        avg = (self.i_sum / self.n * 1000) if self.n else 0.0
        win = time.ticks_diff(time.ticks_ms(), self._t0) / 1000
        out = {"i_avg_ma": round(avg, 2),
               "i_max_ma": round(self.i_max * 1000, 2),
               "e_mj": round(self.e_mj, 1),
               "win_s": round(win, 1),
               "vbus_v": round(self.ina.vbus(), 3)}
        if self.v_min is not None:
            out["v_min"] = round(self.v_min, 3)
        return out
