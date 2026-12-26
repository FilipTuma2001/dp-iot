# t1_power.py -- board 2A bring-up step 1: BUCK_PG, 3V3_AUX (the BME280
# answers), the modem branch (VBUS of the INA228 = 3V3_MDM_SW, MPCIe HD
# tab. 6: 3.0-3.6 V) and back off. import t1_power
import time

import bu

p = bu.safe()
bus = bu.i2c()
bu.check("BUCK_PG", 1, p["BUCK_PG"].value(), p["BUCK_PG"].value() == 1)
bu.check("I2C 0x76 with AUX off", "absent", 0x76 in bus.scan(),
         0x76 not in bus.scan())
p["AUX_EN"].value(1)
time.sleep_ms(10)
bu.check("I2C 0x76 with AUX on", "present", 0x76 in bus.scan(),
         0x76 in bus.scan())
bu.check("I2C 0x40 (INA228)", "present", 0x40 in bus.scan(),
         0x40 in bus.scan())
bu.ina_setup(bus)
v0 = bu.vbus_v(bus)
bu.check("VBUS branch off", "< 0.3 V", "%.3f V" % v0, v0 < 0.3)
bu.branch(True)
time.sleep_ms(200)
v1 = bu.vbus_v(bus)
bu.check("VBUS branch on", "3.0-3.6 V", "%.3f V" % v1, 3.0 <= v1 <= 3.6)
bu.info("current branch on", "%.2f mA" % bu.current_ma(bus))
bu.branch(False)
time.sleep_ms(500)
v2 = bu.vbus_v(bus)
bu.check("VBUS branch off again", "< 0.3 V", "%.3f V" % v2, v2 < 0.3)
bu.done("t1_power")
