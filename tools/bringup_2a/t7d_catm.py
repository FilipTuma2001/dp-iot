# t7d_catm.py -- board 2A: is there LTE-M (Cat-M) at this place, on TMCZ and
# on VF CZ (AT+COPS=1 with <AcT> 8)? For each network heard: the signal, a
# ping, the supply while it transmits (the Mini PCIe HD tab. 21 gives peaks
# of 0.5-0.6 A) and 30 s of idle. "none" is a result too, the TMCZ and VF
# cells may simply not reach here. At the end back to NB-IoT on TMCZ, as
# t7c_net left it. 3 to 12 minutes. import t7d_catm
import bu
import mdm
import mnet

NETS = ("23001", "23003")
KIT = {"23001": "B20", "23003": "B8"}
CATM = 8


def one(m, plmn):
    m.reset()
    if not m.lock(plmn, CATM):
        q = [x for x in m.at('AT+QENG="servingcell"', 3000).split("\n")
             if "QENG" in x and x[:2] != "AT"]
        bu.info("%s LTE-M" % plmn, "none (%s)" % (q[0] if q else "-"))
        return
    m.idle(3)
    got, band, rsrp = m.cell()
    bu.info("%s LTE-M" % plmn, "%s, %s, RSRP %s dBm (kit %s)"
            % (got, band, rsrp, KIT[plmn]))
    m.reset()
    ms = m.ping()
    bu.check("  ping 8.8.8.8", "an answer", "%s ms" % ms, ms is not None)
    bu.check("  3V3_MDM while sending", ">= 3.1 V", "%.3f V at max %.0f mA"
             % (m.v_min, m.i_max), m.v_min >= 3.1)
    m.idle(15)
    m.phase("  registered, idle", 0, 30)


def body(m):
    if not m.start() or not m.sim():
        return
    m.at("AT+CPSMS=0")
    m.at("AT+COPS=0", 60000)
    m.at('AT+QCFG="iotopmode",0,1')
    m.cfun(0)
    m.urcs()
    m.cfun(1)
    m.idle(3)
    m.rebooted()
    try:
        for plmn in NETS:
            one(m, plmn)
    finally:
        print("-- back to NB-IoT")
        m.at("AT+COPS=0", 60000)
        m.at('AT+QCFG="iotopmode",1,1')
        m.cfun(0)
        m.cfun(1)
        m.sim()                          # else +CME ERROR 13
        m.home()
        bu.info("iotopmode", mdm.line(m.at('AT+QCFG="iotopmode"'), "+Q"))
        m.power_down()


mnet.main("t7d_catm", body)
