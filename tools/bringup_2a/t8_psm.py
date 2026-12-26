# t8_psm.py -- board 2A bring-up step 8 (after t7c_net): PSM of the card on
# TMCZ NB-IoT, T3412 1 h, T3324 10 s. The floor in PSM, then ROUNDS times
# the two ways back to the network: PERST# 550 ms out of PSM, and the modem
# branch off for 5 s. Each one: the start, the registration, one ping, PSM
# again -- its time and its energy, and from both the pause from which the
# branch off is cheaper than PSM. About 10 minutes. import t8_psm
import time

import bu
import mnet

ROUNDS = 3
OFF_S = 5
AGAIN_S = 90                 # PSM again after the ping
FLOOR_S = 20


def back(m, how, ip0):
    """One way back. -> dict; "psm" False = it did not sleep again."""
    r = {"how": how, "psm": False}
    if how == "branch":
        m.off()
        time.sleep_ms(OFF_S * 1000)
        m.reset()
        t0 = time.ticks_ms()
        if not m.start_quiet():
            return r
    else:
        m.reset()
        t0 = time.ticks_ms()
        w = m.perst()
        x, _ = m.wait_line(("RDY",), 15)
        if not bu.check("PERST# %.0f ms -> RDY" % w, "RDY", x, bool(x)):
            return r
    r["rdy"] = m.since(t0)
    m.wait_line(("APP RDY",), 3)
    m.started()
    m.urcs()
    if m.wait_reg(120, 0.2) is None:
        return r
    r["reg"] = m.since(t0)
    ip = m.ip()
    r["ip"] = "same" if ip == ip0[0] else "new"
    ip0[0] = ip
    r["ping"] = m.ping()
    r["data"] = m.since(t0)
    r["psm"] = m.asleep(AGAIN_S)
    ma, r["mj"], r["s"] = m.charge()
    r["max"] = m.i_max
    return r


def body(m):
    if not m.start() or not m.sim():
        return
    if not m.psm_version():              # active only after a new start
        m.power_down()
        m.off()
        time.sleep_ms(2000)
        if not m.start() or not m.sim():
            return
    m.setup()
    if not m.arm():
        m.finish()
        return
    floor = m.phase("the floor in PSM", 5, 90)
    rows, ip0 = [], [None]               # the address is never printed
    for k in range(ROUNDS):
        for how in ("perst", "branch"):
            print("-- round %d, %s" % (k + 1, how))
            r = back(m, how, ip0)
            rows.append(r)
            if not r["psm"]:
                print("   no PSM again -> a new request")
                m.off()
                time.sleep_ms(2000)
                if not m.start() or not m.arm():
                    m.finish()
                    return
            m.phase("floor", 3, FLOOR_S)
    print("\nhow     RDY[s] reg[s] data[s] ping[ms] PSM[s]  E[J]  max[mA] IP")
    e = {"perst": [], "branch": []}
    for r in rows:
        print("%-7s %6.1f %6.1f %7.1f %8s %6.1f %6.2f %7.0f %s"
              % (r["how"], r.get("rdy", -1), r.get("reg", -1),
                 r.get("data", -1), r.get("ping"), r.get("s", -1),
                 r.get("mj", 0) / 1000, r.get("max", 0),
                 r.get("ip", "-") if r["psm"] else "NO PSM"))
        if r["psm"]:
            e[r["how"]].append(r["mj"] / 1000)
    if e["perst"] and e["branch"]:
        a = sum(e["perst"]) / len(e["perst"])
        b = sum(e["branch"]) / len(e["branch"])
        p = floor * 3.33 / 1000
        bu.info("mean E perst / branch", "%.2f / %.2f J" % (a, b))
        bu.info("branch off is cheaper", "from a pause of %.1f min"
                % ((b - a) / p / 60) if b > a else "always")
    m.finish()


mnet.main("t8_psm", body)
