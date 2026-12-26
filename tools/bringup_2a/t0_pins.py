# t0_pins.py -- board 2A bring-up step 0: the safe output states (B4 step
# 1) and every input read once. Run with USB connected, the button released,
# the Mini PCIe card fitted. import t0_pins
import bu

p = bu.safe()
for name in bu.OUT:
    bu.check(name, 0, p[name].value(), p[name].value() == 0)
bu.check("BUCK_PG (TPS63070)", 1, p["BUCK_PG"].value(),
         p["BUCK_PG"].value() == 1)
bu.check("BTN_USER (released)", 1, p["BTN_USER"].value(),
         p["BTN_USER"].value() == 1)
bu.check("PGOOD_N (USB in)", 0, p["PGOOD_N"].value(),
         p["PGOOD_N"].value() == 0)
bu.check("MDM_LED (branch off)", 1, p["MDM_LED"].value(),
         p["MDM_LED"].value() == 1)
bu.info("MDM_RI (branch off)", p["MDM_RI"].value())
bu.info("CHG_N", p["CHG_N"].value())
bu.info("INA_ALERT", p["INA_ALERT"].value())
bu.done("t0_pins")
