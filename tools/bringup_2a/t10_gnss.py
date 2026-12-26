# t10_gnss.py -- board 2A: the GNSS antenna. The satellites and their C/N0
# from the GSV sentences (they come before a fix, GNSS AN V1.2 2.2.8),
# every 10 s for at most LIMIT_S; a fix ends it. GNSS shares the receiver
# with LTE (1.3), so it gets the priority here ("priority",0, not saved)
# and the radio is off (CFUN=0). At a window or outside, the first fix
# without XTRA takes minutes. No coordinates are printed. import t10_gnss
import time

import bu
import mnet

LIMIT_S = 300
STRONG = 30                  # dB-Hz: the navigation message can be decoded


def sky(r):
    """(satellites tracked, strong ones, the best C/N0) of GSV lines."""
    cn = []
    for x in r.split("\n"):
        if "GSV" not in x or x[:2] == "AT":
            continue
        p = x.split("$")[-1].split("*")[0].split(",")
        for i in range(7, len(p), 4):
            if p[i].strip().isdigit():
                cn.append(int(p[i]))
    return len(cn), len([c for c in cn if c >= STRONG]), max(cn or [0])


def body(m):
    if not m.start():
        return
    m.cfun(0)
    m.phase("radio off", 3, 10)
    m.at('AT+QGPSCFG="nmeasrc",1')
    r = m.at('AT+QGPSCFG="priority",0,0')
    bu.info("GNSS priority", "OK" if "OK" in r else "refused")
    r = m.at("AT+QGPS=1", 3000)
    if not bu.check("AT+QGPS=1", "OK", "OK" if "OK" in r else r[-30:],
                    "OK" in r):
        m.power_down()
        return
    m.phase("GNSS on", 3, 10)
    t, top, most, fix = time.ticks_ms(), 0, 0, None
    while m.since(t) < LIMIT_S and fix is None:
        m.idle(10)
        n, s, best = sky(m.at('AT+QGPSGNMEA="GSV"', 2000))
        top, most = max(top, best), max(most, s)
        print("   %4.0f s: %d satellites, %d over %d dB-Hz, best %d"
              % (m.since(t), n, s, STRONG, best))
        if "+QGPSLOC:" in m.at("AT+QGPSLOC=2", 2000):
            fix = m.since(t)
    bu.check("the antenna hears", "best C/N0 >= 25", "%d dB-Hz" % top,
             top >= 25)
    bu.info("fix", "%.0f s" % fix if fix else "none in %d s (%d strong at "
            "most, 4 are needed)" % (LIMIT_S, most))
    m.at("AT+QGPSEND", 3000)
    m.at('AT+QGPSCFG="priority",1,0')
    m.phase("GNSS off", 3, 10)
    m.power_down()


mnet.main("t10_gnss", body)
