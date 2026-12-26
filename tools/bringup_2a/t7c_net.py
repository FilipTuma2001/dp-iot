# t7c_net.py -- board 2A bring-up step 7, parts b and c (SIM in, LTE
# antenna on MAIN): the SIM, NB-IoT on the operator's own choice, then on
# TMCZ, the signal against the kit, a ping, and the current of a registered
# card, awake and in sleep (DTR high). Leaves the card on NB-IoT only,
# locked to TMCZ (t8 goes on from there). About 6 minutes, the first search
# may take longer (B20 only; B3, B8 and B20 stay in the card). import t7c_net
import time

from machine import Pin

import bu
import mdm
import mnet

AUTO_S = 150                 # B20 only: 13-157 s by the signal
KIT = {"23001": -79, "23003": -76}       # median RSRP of the kit, 21.-24. 12.


def show(m, what):
    plmn, band, rsrp = m.cell()
    bu.info(what, "%s, %s, RSRP %s dBm (kit %s)"
            % (plmn, band, rsrp, KIT.get(plmn, "-")))
    return plmn


def find(m):
    """The first registration of the card: the module's own choice, then
    each network by hand (a network on the forbidden list of the SIM is
    only tried by hand)."""
    t = m.wait_reg(AUTO_S)
    if t is not None:
        return bu.check("registration (auto)", "<= %d s" % AUTO_S,
                        "%.1f s" % t, True)
    print("   nothing by itself -> by hand")
    for plmn in ("23001", "23003"):
        if m.lock(plmn):
            return bu.check("registration (by hand)", "23001 / 23003", plmn,
                            True)
        print("   %s: no" % plmn)
    return bu.check("registration", "any", "none", False)


def why(m):
    for c in ("AT+CEREG?", 'AT+QENG="servingcell"', "AT+QCSQ",
              'AT+QCFG="emmcause"', "AT+CEER", "AT+CFUN?", "AT+COPS?",
              'AT+QCFG="iotopmode"', 'AT+QCFG="band"'):
        r = [x for x in m.at(c, 5000).split("\n") if x and x[:2] != "AT"]
        bu.info(c, " | ".join(r))
    print("   AT+COPS=? ... (up to 3 min)")
    bu.info("networks heard", mdm.line(m.at("AT+COPS=?", 180000), "+C"))


def body(m):
    if not m.start() or not m.sim():
        return
    m.psm_version()
    m.at("AT+CPSMS=0")
    for c in ('AT+QCFG="psm/enter"', "AT+QPSMEXTCFG?"):
        bu.info(c, mdm.line(m.at(c), "+Q"))
    for c in ('AT+QCFG="servicedomain"', "AT+COPS?"):
        bu.info(c, mdm.line(m.at(c), "+"))
    m.cfun(0)
    m.setup()
    m.bands(mnet.B20)
    m.urcs()
    m.reset()
    m.cfun(1)
    if not find(m):
        why(m)
        m.at("AT+COPS=0", 60000)
        m.bands(mnet.EUROPE, 0)
        m.power_down()
        return
    m.idle(3)
    first = show(m, "first network")
    if first != mnet.PLMN:
        ok = m.lock()
        m.idle(3)
        got = show(m, "after the lock")
        if not bu.check("lock to TMCZ", mnet.PLMN, got,
                        ok and got == mnet.PLMN):
            m.at("AT+COPS=0", 180000)
            m.power_down()
            return
    else:
        m.lock()
    ms = m.ping()
    bu.check("ping 8.8.8.8", "an answer", "%s ms" % ms, ms is not None)
    m.wait_line(("+QCSCON: 1,0", "+QCSCON: 0"), 40)
    m.phase("registered, idle", 2, 60)
    m.at("AT+QSCLK=1")
    dtr = Pin(8, Pin.OUT, value=1)
    m.phase("registered, sleep", 5, 60)
    t0 = time.ticks_ms()
    dtr.value(0)
    while m.since(t0) < 10:
        if "OK" in m.at("AT", 60):
            break
    bu.check("DTR low -> OK", "<= 10 s", "%.2f s" % m.since(t0),
             m.since(t0) < 10)
    m.at("AT+QSCLK=0")
    m.bands(mnet.EUROPE, 0)
    m.power_down()


mnet.main("t7c_net", body)
