# health.py -- the network health in cycle A (once an hour per combo).
# Role: RIGHT AFTER the PUBACK of the telemetry, with the MQTT connection
#   still open (the radio is still RRC connected, nothing sets up a new
#   connection): RTT (AT+QPING 3x), DNS (AT+QIDNSGIP of the hub; a
#   near-zero time = the module's cache -> two names never used otherwise),
#   DL = 3 messages from the cloud (C2D) asked for by dl_req; the results go
#   into the NEXT telemetry (health, dl). A module restart during it = why
#   mdm_restart and no DNS for HEALTH_DNS_OFF_S.
# 12.2 R3: a DL from idle (idle_req: dl_req mode idle + delay_s; after
#   the 3 messages SILENT until IDLE_WAIT_S -> dl.idle) and the NAT probe
#   of BLE "nat" (nat_probe: its own connection, by hand only).
# Does not: publish telemetry (mode_a / tx).
# Public: due, dl_start, t_rel_note, idle_req, after_pub, drain_late,
#   diagnose,
#   dns_allowed, nat_probe, DL_N.
# Called by: mode_a; rotation.run_mode (N).
import time

import json

import config as cfg
from atparse import cereg_fields, qeng_serving
from report import DEVICE_ID, TOPIC, USERNAME, base_msg
from util import log


# C2D lines: +QMTRECV: 0,<pkt id>,"<topic>",<len>,"<payload>" (recv/mode
# 0,0,1; checked by hand). The topic carries the message properties URL-
# encoded behind "devicebound/" (%24.to=...&%24.ct=...&dl_id=..&k=..). The
# packet id repeats between connections and the portal sets no $.mid ->
# pairing ONLY by dl_id + k. At._rx_seen books every +QMTRECV / +QMTSTAT
# of ANY read (modem.mq_rx), so none is lost in another wait.


# HEALTH_RTT_S, HEALTH_DNS_ALT and HEALTH_DNS_HOST are read from
# config (getattr, these defaults) -- the alternative names must be
# resolvable from the APN (pitfall 159), HEALTH_DNS_HOST = one name always (tests only)
HEALTH_RTT_S = 3600            # once an hour per combo
HEALTH_DNS_OFF_S = 86400       # no DNS this long after a restart in it
HEALTH_DNS_CACHE_MS = 20       # faster than this = the module's DNS cache
HEALTH_DNS_ALT = ("global.azure-devices-provisioning.net", "pool.ntp.org")
DNS_TIMEOUT_S = 20             # the answer of AT+QIDNSGIP
DNS_LATE_S = 60                # a late +QIURC "dnsgip" awaited until then
DNS_BACKOFF_S = 86400          # no alternative names on the combo after
#                                a timeout (the hub name still)
PING_N = 3
PING_EACH_S = 4
DL_N = 3
DL_WAIT_S = 20                 # from the PUBACK
DL_SUB_ID = 7                  # QMTSUB packet id
DL_LATE_MAX = 99
# diagnose(): the whole call, one ping, the DNS of the hub, the size
IDLE_WAIT_S = 35               # R3: silent until this long after the PUBACK
IDLE_MARGIN_S = 3              # R3: delay_s = t_rel + this ...
IDLE_DELAY_MAX_S = 25          # ... at most (NAT of the APN: 30-40 s)
IDLE_NAT_S = 22                # R3: t_rel above it -> the test cannot work
NAT_SILENCE_S = (20, 30, 40, 50, 60)   # R3: the BLE "nat" probe
NAT_GRACE_S = 10               # ... the C2D awaited until silence + this
NAT_KEEPALIVE_S = 120          # MQTT keepalive during it (40 s otherwise:
                               # a PINGREQ would refresh the NAT)
DIAG_FAIL_MAX_S = 20
DIAG_PING_S = 4
DIAG_DNS_S = 10
DIAG_CTX_B = 300

STATE = {"t": {}, "dns_off": None, "dns_cached": False, "alt": 0,
         "late": 0, "sess": None, "dns_bo": {}}


def _cfg(name, default):
    return getattr(cfg, name, default)


def _backoff(combo, now=None):
    """Alternative names skipped on this combo (24 h after a timeout)."""
    t = STATE["dns_bo"].get(combo)
    if t is None:
        return False
    now = _ticks() if now is None else now
    if time.ticks_diff(now, t) >= 0:
        STATE["dns_bo"].pop(combo, None)
        return False
    return True


def _ticks():
    return time.ticks_ms()


def due(combo, now=None):
    """Once per HEALTH_RTT_S per combo (in RAM: after a restart
    the first A of each combo measures)."""
    now = _ticks() if now is None else now
    t = STATE["t"].get(combo)
    return t is None or time.ticks_diff(now, t) >= \
        _cfg("HEALTH_RTT_S", HEALTH_RTT_S) * 1000


def dns_allowed(now=None):
    off = STATE["dns_off"]
    if off is None:
        return True
    now = _ticks() if now is None else now
    if time.ticks_diff(now, off) >= 0:
        STATE["dns_off"] = None
        return True
    return False


def topic(device_id):
    return "devices/%s/messages/devicebound/#" % device_id


# ----------------------------------------------------------------- C2D
def crc32(s):
    """CRC-32 (IEEE, as zlib.crc32 on the RPi) of a short ASCII string,
    bitwise: no table, no binascii (not in every MicroPython build)."""
    c = 0xFFFFFFFF
    for ch in s.encode() if isinstance(s, str) else s:
        c ^= ch
        for _i in range(8):
            c = (c >> 1) ^ (0xEDB88320 if c & 1 else 0)
    return c ^ 0xFFFFFFFF


def payload_ok(p, dl_id, k):
    """The C2D body of the bridge: dl_id=<id>;k=<k>;c=<crc32 hex of
    "<id>|<k>">."""
    want = "c=%08x" % crc32("%s|%s" % (dl_id, k))
    return want in p and ("dl_id=%s;" % dl_id) in p and (";k=%s;" % k) in p


def _unq(s):
    """%XX -> the character (the property names and values)."""
    out, i, n = "", 0, len(s)
    while i < n:
        if s[i] == "%" and i + 3 <= n:
            try:
                out += chr(int(s[i + 1:i + 3], 16))
                i += 3
                continue
            except ValueError:
                pass
        out += s[i]
        i += 1
    return out


def parse_recv(line):
    """+QMTRECV: 0,<id>,"<topic>",<len>,"<payload>" -> (props, payload) or
    None. Properties = the URL-encoded pairs behind "devicebound/"."""
    if isinstance(line, bytes):
        line = line.decode("utf-8", "ignore")
    i = line.find('"')
    j = line.find('"', i + 1)
    if i < 0 or j < 0:
        return None
    tp = line[i + 1:j]
    rest = line[j + 1:]
    p = rest.split(",", 2)
    try:
        n = int(p[1])
        body = p[2][1:1 + n] if len(p) > 2 and p[2][:1] == '"' else p[2]
    except (IndexError, ValueError):
        body = rest.rsplit('"', 2)[-2] if rest.count('"') >= 2 else ""
    props = {}
    k = tp.find("devicebound/")
    if k >= 0:
        for part in tp[k + 12:].split("&"):
            if "=" in part:
                a, b = part.split("=", 1)
                props[_unq(a)] = _unq(b)
    return props, body


def drain_late(modem):
    """Every A: a +QMTRECV that came outside a DL window (after it, before
    the close) counts as late in the next dl block; +QMTSTAT is logged."""
    q = getattr(modem, "mq_rx", None)
    if not q:
        return
    for _t, ln in q:
        if ln.startswith(b"+QMTRECV:"):
            STATE["late"] = min(DL_LATE_MAX, STATE["late"] + 1)
        elif not ln.replace(b" ", b"").endswith(b",5"):
            # 5 = the server closed after OUR disconnect (MQTT AN tab. 2)
            log("A: %s outside a DL window" % ln.decode("utf-8", "ignore")
                [:40])
    del q[:]


def dl_start(modem, dl_id, device_id):
    """Right after QMTCONN: what came before is late; subscribe to
    devicebound (QoS 1). Returns the DL state or None (subscription
    refused -> no dl_req, the result says no_sub)."""
    drain_late(modem)
    if STATE["sess"] is None:
        # does the module keep the session setting? Once per start
        r = modem.at('AT+QMTCFG="session",0', wait=0.5, expect=None) or ""
        STATE["sess"] = " ".join(r.replace("OK", "").split())[:30] or "-"
        log("A: DL: QMTCFG session reads %r" % STATE["sess"])
    t_sub = _ticks()
    st = {"id": dl_id, "sub_ok": modem.mqtt_sub(DL_SUB_ID,
                                                topic(device_id))}
    if _cfg("DL_SUB_MS", True):
        st["sub_ms"] = time.ticks_diff(_ticks(), t_sub)
    if not st["sub_ok"]:
        log("A: DL: QMTSUB refused -- no downlink test this time")
    return st


def t_rel_note(combo, t_rel_s):
    """R3: the release time after the TX of a cycle A, per combo (RAM) --
    the delay of the next DL from idle."""
    if t_rel_s is not None and _cfg("DL_IDLE", True):
        STATE.setdefault("t_rel", {})[combo] = t_rel_s


def idle_req(dl, rq, t_rel_s, combo):
    """R3 (DL_IDLE): one more C2D AFTER the RRC release -- dl_req gets
    mode "idle" and delay_s = t_rel + IDLE_MARGIN_S (at most
    IDLE_DELAY_MAX_S; t_rel of this cycle, else the last one of the combo).
    A network that keeps the RRC over IDLE_NAT_S cannot be tested before
    the NAT of the APN forgets the node -> dl idle "nat_limit"."""
    if not _cfg("DL_IDLE", True):
        return
    rel = STATE.setdefault("t_rel", {})
    if t_rel_s is not None:
        rel[combo] = t_rel_s
    t = rel.get(combo)
    if t is None:
        return                          # no release seen yet on the combo
    if t > IDLE_NAT_S:
        dl["idle"] = "nat_limit"
        return
    rq["mode"] = "idle"
    rq["delay_s"] = min(IDLE_DELAY_MAX_S, int(t + IDLE_MARGIN_S + 0.5))
    dl["idle"] = "wait"


def _idle_wait(modem, meter, dl, r, t_pub, t_msg):
    """R3: after the 3 messages, SILENT (read only, MQTT open) until
    IDLE_WAIT_S after the PUBACK: the release +QCSCON: 1,0 and the
    message of mode idle. -> r["idle"] ok (it came after the release,
    idle_ms = release -> message) / rrc_still (before the release: not a
    paging) / timeout; idle_e_mj outside e_tx."""
    e0 = meter.e_mj
    q = modem.mq_rx
    while t_msg is None and \
            time.ticks_diff(_ticks(), t_pub) < IDLE_WAIT_S * 1000:
        modem.urc_lines()               # READ: books +QCSCON, +QMTRECV
        while q:
            t, ln = q.pop(0)
            pr = parse_recv(ln)
            if pr and pr[0].get("mode") == "idle" \
                    and pr[0].get("dl_id") == str(dl["id"]):
                t_msg = t
        if t_msg is None:
            modem._pause(50)
    rel = modem.rrc_rel_at
    if t_msg is None:
        r["idle"] = "timeout"
    elif rel is not None and time.ticks_diff(t_msg, rel) >= 0:
        r["idle"] = "ok"
        r["idle_ms"] = time.ticks_diff(t_msg, rel)
    else:
        r["idle"] = "rrc_still"
    r["idle_e_mj"] = round(meter.e_mj - e0, 1)
    log("A: DL idle %s (%s ms after the release)"
        % (r["idle"], r.get("idle_ms")))


def _nat_one(modem, tx, slot, rid, s):
    """One silence of s seconds: the nat_req, then READ only until s +
    NAT_GRACE_S for the C2D of dl_id rid. -> [s, ok / timeout / pub_fail,
    ms after the request or None]."""
    req = base_msg(slot, "nat_req")
    req["dl_req"] = {"id": rid, "n": 0, "mode": "nat", "delay_s": s}
    tx._next_id()
    if modem.publish(tx.msg_id, TOPIC, json.dumps(req)) is None:
        return [s, "pub_fail", None]
    t0, got = _ticks(), None
    q = modem.mq_rx
    while got is None and \
            time.ticks_diff(_ticks(), t0) < (s + NAT_GRACE_S) * 1000:
        modem.urc_lines()
        while q:
            t, ln = q.pop(0)
            pr = parse_recv(ln)
            if pr and pr[0].get("dl_id") == str(rid) \
                    and pr[0].get("mode") == "nat":
                got = t
        if got is None:
            modem._pause(100)
    return [s, "ok" if got is not None else "timeout",
            time.ticks_diff(got, t0) if got is not None else None]


def nat_probe(ctx, slot):
    """R3, by hand (BLE "nat", never in the rotation): how long does
    the NAT of the APN keep a silent node reachable? One MQTT connection
    (keepalive NAT_KEEPALIVE_S, MQTT AN 3.2.1), subscribed; for each
    silence of NAT_SILENCE_S a nat_req and the one C2D the bridge sends
    that much later. The nat_probe message is sent here."""
    from secrets import HUB, SAS_TOKEN
    modem, meter, tx = ctx["modem"], ctx["meter"], ctx["tx"]
    m = base_msg(slot, "nat_probe")
    m["plmn"], m["rat"] = slot.get("plmn"), slot.get("rat")
    e0 = meter.e_mj
    modem.at('AT+QMTCFG="keepalive",0,%d' % NAT_KEEPALIVE_S, expect=None)
    res = []
    try:
        conn = modem.mqtt_connect(HUB, DEVICE_ID, USERNAME, SAS_TOKEN)
        if conn is None:
            m["why"] = "no_mqtt"
        else:
            base = 9000000 + (ctx.get("seq", 0) % 10000) * 10
            st = dl_start(modem, base, DEVICE_ID)
            if not st.get("sub_ok"):
                m["why"] = "no_sub"
            for i, s in enumerate(NAT_SILENCE_S if st.get("sub_ok")
                                  else ()):
                res.append(_nat_one(modem, tx, slot, base + i, s))
                log("N: silence %d s -> %s" % (s, res[-1][1]))
                if res[-1][1] == "pub_fail":
                    break
            modem.mqtt_close()
    finally:
        modem.at('AT+QMTCFG="keepalive",0,40', expect=None)
    m["silence"] = res
    m["e_mj"] = round(meter.e_mj - e0, 1)
    tx.send(m, "N")
    return {"ok": bool(res) and res[-1][1] != "pub_fail"}


def dns_host(combo, hub):
    """Which name to ask -> (host, dns_h). HEALTH_DNS_HOST (config)
    always wins (tests); the hub name until the module's cache shows,
    then the alternative names of HEALTH_DNS_ALT -- not on a combo in
    backoff (24 h after a timeout: dns_h "backoff", the hub name)."""
    forced = _cfg("HEALTH_DNS_HOST", None)
    if forced:
        return forced, "cfg"
    if not STATE["dns_cached"]:
        return hub, "hub"
    if _backoff(combo):
        return hub, "backoff"
    alt = _cfg("HEALTH_DNS_ALT", HEALTH_DNS_ALT) or (hub,)
    i = STATE["alt"] % len(alt)
    STATE["alt"] += 1
    return alt[i], "alt%d" % (i + 1)


def after_pub(ctx, combo, hub, dl):
    """Sender.send(hold=...): RIGHT after the PUBACK, the connection open.
    Ping, DNS, then the DL wait. Never raises (the caller guards it too).
    Returns {"health": {...}, "dl": {...} or None}. A DNS
    timeout leaves the query OPEN in the module (pitfall 159: the next
    cycle A failed 15 / 15) -- its late +QIURC "dnsgip" is awaited in the
    wait loop below, up to DNS_LATE_S from the query."""
    modem, meter = ctx["modem"], ctx["meter"]
    t_pub = _ticks()
    STATE["t"][combo] = t_pub
    if dl is not None and dl.get("idle") == "wait":
        modem.rrc_rel_at = None         # R3: the first release after PUBACK
    rdy0 = getattr(modem, "mdm_rdy_n", 0)
    h = {}
    h.update(modem.ping_probe(getattr(cfg, "HEALTH_PING_HOST", "8.8.8.8"),
                              PING_N, PING_EACH_S))
    t_q = None
    if getattr(modem, "mdm_rdy_n", 0) == rdy0 and dns_allowed():
        host, h["dns_h"] = dns_host(combo, hub)
        t_q = _ticks()
        h.update(modem.dns_probe(host, timeout_s=DNS_TIMEOUT_S))
        if h.get("dns_ok") and h.get("dns_ms", 99) < HEALTH_DNS_CACHE_MS \
                and not STATE["dns_cached"]:
            STATE["dns_cached"] = True
            log("A: DNS %d ms = the module's cache -> other names from now"
                % h["dns_ms"])
        if h.get("dns_err") == "timeout":
            if h["dns_h"].startswith("alt"):
                STATE["dns_bo"][combo] = time.ticks_add(
                    _ticks(), DNS_BACKOFF_S * 1000)
                log("A: !! DNS %s timeout -> no alternative names on %s for "
                    "%d h (O3)" % (host, combo, DNS_BACKOFF_S // 3600))
        else:
            t_q = None                    # answered: nothing pending
        if "dns_err" in h:
            # ONE type in InfluxDB: dns_probe gives 565 (int) or "timeout"
            # (str) -- a field of both types in one shard = HTTP 422, the
            # WHOLE telemetry point lost (the bridge maps int -> float)
            h["dns_err"] = str(h["dns_err"])
    elif not dns_allowed():
        h["dns_h"] = "off"
    if getattr(modem, "mdm_rdy_n", 0) != rdy0:
        h["why"] = "mdm_restart"
        STATE["dns_off"] = time.ticks_add(_ticks(), HEALTH_DNS_OFF_S * 1000)
        log("A: !! module restarted during ping/DNS -> no DNS for %d h "
            "(D6.1)" % (HEALTH_DNS_OFF_S // 3600))
    log("A: health: rtt %s/%s/%s ms lost %s, dns %s ms (%s, %s)"
        % (h.get("rtt_min_ms"), h.get("rtt_avg_ms"), h.get("rtt_max_ms"),
           h.get("rtt_lost"), h.get("dns_ms"), h.get("dns_h"),
           h.get("dns_ok", h.get("dns_err"))))
    out = {"health": h, "dl": None}
    restarted = h.get("why") == "mdm_restart"
    dns = {"t_q": t_q, "h": h} if t_q is not None and not restarted \
        else None
    if dl is not None or dns is not None:
        out["dl"] = dl_wait(modem, meter, dl, t_pub, restarted, dns)
    if dns is not None:
        log("A: DNS late: %s" % (h.get("dns_late_ms", h.get("dns_late"))))
    return out


def _dns_line(dns, ln):
    """One line of the wait loop -- the late dnsgip header?"""
    if not ln.startswith('+QIURC: "dnsgip"'):
        return False
    p = ln.split(",")
    if len(p) < 4:
        return False                      # an address line
    h = dns["h"]
    h["dns_late_ms"] = time.ticks_diff(_ticks(), dns["t_q"])
    try:
        res = int(p[1])
    except ValueError:
        res = None
    if res:
        h["dns_late_err"] = str(res)      # a string like health.dns_err
    return True


def dl_wait(modem, meter, dl, t_pub, restarted=False, dns=None):
    """Read until 3 own messages, +QMTSTAT, or DL_WAIT_S
    after the PUBACK. Result for the next telemetry (None without a DL
    test). With a DNS query left open (dns) the same loop reads
    on until its late +QIURC "dnsgip" or DNS_LATE_S from the query ->
    health.dns_late_ms, or health.dns_late = "none"."""
    e0 = meter.e_mj
    r = None
    if dl is not None:
        r = {"n_ok": 0, "dup": 0, "bad": 0, "late": STATE["late"],
             "order_ok": True, "why": "timeout"}
        STATE["late"] = 0
        if dl.get("sub_ms") is not None:
            r["sub_ms"] = dl["sub_ms"]      # a late subscription?
        if not dl.get("sub_ok"):
            r["why"] = "no_sub"
        elif restarted:
            r["why"] = "mdm_restart"
    dl_on = r is not None and r["why"] == "timeout"
    seen, last_k = {}, 0
    t_idle = None                       # R3: the message of mode idle
    q = modem.mq_rx
    while dl_on or dns is not None:
        while dl_on and q:
            t, ln = q.pop(0)
            if ln.startswith(b"+QMTSTAT:"):
                r["why"] = "mqtt_closed"
                r["stat"] = ln.decode("utf-8", "ignore")[9:].strip()[:8]
                break
            pr = parse_recv(ln)
            if pr is None:
                r["bad"] += 1
                continue
            props, body = pr
            if props.get("dl_id") != str(dl["id"]):
                r["late"] = min(DL_LATE_MAX, r["late"] + 1)
                continue
            if props.get("mode") == "idle":
                t_idle = t              # early: no paging (rrc_still)
                continue
            k = props.get("k")
            if k in seen:
                r["dup"] += 1
                continue
            if not payload_ok(body, dl["id"], k):
                r["bad"] += 1
                continue
            try:
                ki = int(k)
            except (TypeError, ValueError):
                r["bad"] += 1
                continue
            seen[k] = True
            if ki <= last_k:
                r["order_ok"] = False
            last_k = ki
            r["n_ok"] += 1
            if 1 <= ki <= DL_N:
                r["lat%d_ms" % ki] = max(0, time.ticks_diff(t, t_pub))
        if dl_on and (r["why"] == "mqtt_closed" or r["n_ok"] >= DL_N or
                      time.ticks_diff(_ticks(), t_pub) >= DL_WAIT_S * 1000):
            if r["why"] != "mqtt_closed" and r["n_ok"] >= DL_N:
                r["why"] = "ok"
            dl_on = False
            r["t_wait_s"] = round(time.ticks_diff(_ticks(), t_pub) / 1000.0,
                                  1)
            r["e_mj"] = round(meter.e_mj - e0, 1)
            log("A: DL %d/%d (%s) in %.1f s, late %d, dup %d, bad %d"
                % (r["n_ok"], DL_N, r["why"], r["t_wait_s"], r["late"],
                   r["dup"], r["bad"]))
        if dns is not None and time.ticks_diff(
                _ticks(), dns["t_q"]) >= DNS_LATE_S * 1000:
            dns["h"]["dns_late"] = "none"
            dns = None
        if not (dl_on or dns is not None):
            break
        for ln in modem.urc_lines():    # READ: _rx_seen books +QMTRECV
            if dns is not None and _dns_line(dns, ln):
                dns = None
        modem._pause(50)
    if r is not None and "t_wait_s" not in r \
            and r["why"] not in ("no_sub", "mdm_restart"):
        r["t_wait_s"] = round(time.ticks_diff(_ticks(), t_pub) / 1000.0, 1)
        r["e_mj"] = round(meter.e_mj - e0, 1)
    if r is not None and dl.get("idle") == "nat_limit":
        r["idle"] = "nat_limit"
    elif r is not None and dl.get("idle") == "wait" \
            and r["why"] not in ("mqtt_closed", "no_sub", "mdm_restart"):
        _idle_wait(modem, meter, dl, r, t_pub, t_idle)
    return r


def diagnose(modem, meter=None, hub=None, full=True):
    """The network state at the moment cycle A failed -> fail_ctx of the
    message that goes to the queue. The module must answer AT first (else
    {"at": false} and nothing more: it may sleep). Then AT+CEREG? (AT
    manual 9.8), AT+QCSCON? (6.17), AT+QENG="servingcell" (QuecCell AN
    2.3), AT+QIACT? / AT+QISTATE? (TCP/IP AN 2.3.2 / 2.3.6), AT+QMTOPEN?
    (MQTT AN 3.2.2), one AT+QPING to HEALTH_PING_HOST (TCP/IP AN 2.3.11)
    and AT+QIDNSGIP of the hub (2.3.14, only when dns_allowed(), pitfall
    159) -- each only while DIAG_FAIL_MAX_S allows it. full=False (a long
    series on one combo): the state queries only, no ping and no DNS.
    <= DIAG_CTX_B."""
    t0 = _ticks()
    e0 = getattr(meter, "e_mj", None)
    lim = _cfg("DIAG_FAIL_MAX_S", DIAG_FAIL_MAX_S) * 1000
    if not modem.at_ready(tries=1):
        return {"at": False}
    out = {}

    def ask(c):
        r = modem.at(c, wait=1.0, expect=None) or ""
        return r if "OK" in r else None
    c = cereg_fields(ask("AT+CEREG?"))
    if c and c.get("stat") is not None:
        out["cereg"] = c["stat"]
    v = modem.payload(ask("AT+QCSCON?"), "+QCSCON:")
    if v:
        try:
            out["rrc"] = int(v.split(",")[1])
        except (IndexError, ValueError):
            pass
    q = qeng_serving(ask('AT+QENG="servingcell"'))
    if q:
        out["qeng"] = q["state"]
        for k in ("pci", "srxlev"):
            if q.get(k) is not None:
                out[k] = q[k]
    r = ask("AT+QIACT?")
    if r is not None:
        out["pdp"] = sum(1 for ln in r.splitlines()
                         if ln.strip().startswith("+QIACT:"))
    r = ask("AT+QISTATE?")
    if r is not None:
        out["sock"] = sum(1 for ln in r.splitlines()
                          if ln.strip().startswith("+QISTATE:"))
    r = ask("AT+QMTOPEN?")
    if r is not None:
        out["mqtt_open"] = 1 if "+QMTOPEN:" in r else 0
    if full and time.ticks_diff(_ticks(), t0) + (DIAG_PING_S + 6) * 1000 \
            <= lim:
        p = modem.ping_probe(getattr(cfg, "HEALTH_PING_HOST", "8.8.8.8"),
                             1, DIAG_PING_S)
        if p.get("rtt_avg_ms") is not None:
            out["ping_ms"] = p["rtt_avg_ms"]
        else:
            out["ping"] = str(p.get("rtt_err"))
    if full and hub and dns_allowed() and \
            time.ticks_diff(_ticks(), t0) + DIAG_DNS_S * 1000 <= lim:
        d = modem.dns_probe(hub, timeout_s=DIAG_DNS_S)
        if d.get("dns_ok"):
            out["dns_ms"] = d.get("dns_ms")
        else:
            out["dns_err"] = str(d.get("dns_err"))
    out["t_s"] = round(time.ticks_diff(_ticks(), t0) / 1000.0, 1)
    if e0 is not None:
        out["e_mj"] = round(meter.e_mj - e0, 1)
    while len(json.dumps(out)) > DIAG_CTX_B and len(out) > 1:
        out.pop(sorted(out)[0])
    log("A: diagnose: %s" % (out,))
    return out
