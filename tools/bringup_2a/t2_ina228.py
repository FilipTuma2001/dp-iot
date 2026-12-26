# t2_ina228.py -- board 2A bring-up step 2: the INA228 (SLYS021A): its ID
# registers, SHUNT_CAL written and read back, the zero with the modem
# branch off (shunt offset <= 1 uV = 33 uA on 30 mOhm, 6.5) and the
# noise of 100 samples. import t2_ina228
import time

import bu

bu.safe()
bus = bu.i2c()
mfr, dev = bu.r16(bus, 0x3E), bu.r16(bus, 0x3F)
bu.check("MANUFACTURER_ID 3Eh", "5449", "%04X" % mfr, mfr == 0x5449)
bu.check("DEVICE_ID 3Fh (DIEID)", "228x", "%04X" % dev, dev >> 4 == 0x228)
cal = bu.ina_setup(bus)
bu.check("SHUNT_CAL read back", bu.SHUNT_CAL, cal, cal == bu.SHUNT_CAL)
cfg = bu.r16(bus, 0x0)
bu.check("CONFIG ADCRANGE", "0x0010", "0x%04X" % cfg, (cfg & 0x10) == 0x10)
adc = bu.r16(bus, 0x1)
bu.check("ADC_CONFIG", "0xBB69", "0x%04X" % adc, adc == 0xBB69)
time.sleep_ms(50)
s = []
for _ in range(100):
    s.append(bu.current_ma(bus))
    time.sleep_ms(5)
m = sum(s) / len(s)
sd = (sum((x - m) ** 2 for x in s) / len(s)) ** 0.5
bu.check("zero, branch off", "|i| <= 0.05 mA", "%.4f mA" % m, abs(m) <= 0.05)
bu.info("noise (100 samples)", "sd %.4f mA, min %.4f, max %.4f"
        % (sd, min(s), max(s)))
bu.done("t2_ina228")
