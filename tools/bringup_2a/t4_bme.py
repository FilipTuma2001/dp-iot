# t4_bme.py -- board 2A bring-up step 4: the BME280 on 3V3_AUX (chip ID
# 0x60, BST-BME280-DS002 5.4.1) and one forced reading in a plausible range.
# import t4_bme
import time

import bu

p = bu.safe()
p["AUX_EN"].value(1)
time.sleep_ms(10)                   # the BME280 starts after its POR
bus = bu.i2c()
cid = bus.readfrom_mem(bu.BME, 0xD0, 1)[0]
bu.check("BME280 chip ID", "0x60", "0x%02X" % cid, cid == 0x60)
try:
    from sensors import BME280      # the driver of the firmware
    t, pr, h = BME280(bus, bu.BME).read()
    bu.check("temperature", "-20..60 C", "%.2f C" % t, -20 <= t <= 60)
    bu.check("pressure", "800..1100 hPa", "%.1f hPa" % pr,
             800 <= pr <= 1100)
    bu.check("humidity", "0..100 %", "%.1f %%" % h, 0 <= h <= 100)
except ImportError:
    bu.info("sensors.py", "not on the Pico -- the ID check only")
bu.done("t4_bme")
