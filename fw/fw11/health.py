# health.py (FW 11.05d) -- network health in cycle A (SPEC_fw1105d D6, D6.1,
# D8, D8.1). Once an hour per combo, RIGHT AFTER the PUBACK of the telemetry
# (the radio is still RRC connected -- inactivity 3.7-20.9 s -- so nothing
# here sets up a new RRC connection, D6.1), with the MQTT connection still
# open:
#   RTT   AT+QPING 3x to HEALTH_PING_HOST (TCP/IP AN 2.3.11)
#   DNS   AT+QIDNSGIP of the hub name (TCP/IP AN 2.3.14); a near-zero time =
#         the module's cache -> two names the firmware never uses otherwise
#   DL    "3 messages from the cloud" (C2D): subscribed right after QMTCONN,
#         the telemetry carries dl_req {id, n}, the RPi bridge sends 3 C2D
#         with dl_id / k / t_tx, we wait DL_WAIT_S from the PUBACK
# The results go into the NEXT telemetry (health, dl): this one is already
# out. A module restart during it (RDY, D11) = health.why mdm_restart and
# no DNS for HEALTH_DNS_OFF_S (24. 10.: QIDNSGIP twice right before a cold
# start of the module on a weak USB supply, D6.1).
#
# C2D lines: +QMTRECV: 0,<pkt id>,"<topic>",<len>,"<payload>" (recv/mode
# 0,0,1; 24. 10. by hand). The topic carries the message properties URL-
# encoded behind "devicebound/" (%24.to=...&%24.ct=...&dl_id=..&k=..). The
# packet id repeats between connections and the portal sets no $.mid ->
# pairing ONLY by dl_id + k. bg95._rx_seen books every +QMTRECV / +QMTSTAT
# of ANY read (modem.mq_rx), so none is lost in another wait.
import time

import config as cfg
from util import log

# 11.05e O3: HEALTH_RTT_S, HEALTH_DNS_ALT and HEALTH_DNS_HOST are read from
# config (getattr, these defaults) -- the alternative names must be
# resolvable from the APN (pitfall 159), HEALTH_DNS_HOST = one name always (test R1 only)
HEALTH_RTT_S = 3600            # once an hour per combo (D6)
HEALTH_DNS_OFF_S = 86400       # no DNS this long after a restart in it
HEALTH_DNS_CACHE_MS = 20       # faster than this = the module's DNS cache
HEALTH_DNS_ALT = ("global.azure-devices-provisioning.net", "pool.ntp.org")
DNS_TIMEOUT_S = 20             # the answer of AT+QIDNSGIP
DNS_LATE_S = 60                # O3: a late +QIURC "dnsgip" awaited until then
DNS_BACKOFF_S = 86400          # O3: no alternative names on the combo after
#                                a timeout (the hub name still)
PING_N = 3
PING_EACH_S = 4
DL_N = 3
DL_WAIT_S = 20                 # from the PUBACK (D8 step 4)
DL_SUB_ID = 7                  # QMTSUB packet id
DL_LATE_MAX = 99

STATE = {"t": {}, "dns_off": None, "dns_cached": False, "alt": 0,
         "late": 0, "sess": None, "dns_bo": {}}


def _cfg(name, default):
    return getattr(cfg, name, default)


def _backoff(combo, now=None):
    """O3: alternative names skipped on this combo (24 h after a timeout)."""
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
    """D6/D8: once per HEALTH_RTT_S per combo (in RAM: after a restart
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
        # D8.1: does the module keep the session setting? Once per start
        r = modem.at('AT+QMTCFG="session",0', wait=0.5, expect=None) or ""
        STATE["sess"] = " ".join(r.replace("OK", "").split())[:30] or "-"
        log("A: DL: QMTCFG session reads %r" % STATE["sess"])
    st = {"id": dl_id, "sub_ok": modem.mqtt_sub(DL_SUB_ID,
                                                topic(device_id))}
    if not st["sub_ok"]:
        log("A: DL: QMTSUB refused -- no downlink test this time")
    return st


def dns_host(combo, hub):
    """O3: which name to ask -> (host, dns_h). HEALTH_DNS_HOST (config)
    always wins (test R1); the hub name until the module's cache shows,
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
    Returns {"health": {...}, "dl": {...} or None}. 11.05e O3: a DNS
    timeout leaves the query OPEN in the module (pitfall 159: the next
    cycle A failed 15 / 15) -- its late +QIURC "dnsgip" is awaited in the
    wait loop below, up to DNS_LATE_S from the query."""
    modem, meter = ctx["modem"], ctx["meter"]
    t_pub = _ticks()
    STATE["t"][combo] = t_pub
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
    """O3: one line of the wait loop -- the late dnsgip header?"""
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
    """D8 step 4/5: read until 3 own messages, +QMTSTAT, or DL_WAIT_S
    after the PUBACK. Result for the next telemetry (None without a DL
    test). 11.05e O3: with a DNS query left open (dns) the same loop reads
    on until its late +QIURC "dnsgip" or DNS_LATE_S from the query ->
    health.dns_late_ms, or health.dns_late = "none"."""
    e0 = meter.e_mj
    r = None
    if dl is not None:
        r = {"n_ok": 0, "dup": 0, "bad": 0, "late": STATE["late"],
             "order_ok": True, "why": "timeout"}
        STATE["late"] = 0
        if not dl.get("sub_ok"):
            r["why"] = "no_sub"
        elif restarted:
            r["why"] = "mdm_restart"
    dl_on = r is not None and r["why"] == "timeout"
    seen, last_k = {}, 0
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
    return r
