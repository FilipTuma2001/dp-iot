# mdm_data.py -- class Data(Sel): TLS, MQTT, publish, DNS and ping.
# Role: the SSL context and the CA upload, MQTT open / connect / close with
#   the reason of a failure (conn_why), publish with the PUBACK result,
#   subscribe (C2D), DNS and ping probes (health), the URC lines for the
#   passive watches.
# Does not: build or queue messages (tx, report).
# Public: class Data; QMTPUB_MAX_B.
# Called by: mdm_psm (class Psm(Data)); tx (QMTPUB_MAX_B).
import time

import util
from at import ESC, URC_TAIL_B
from atparse import pub_result
from mdm_sel import Sel


# AT+QMTPUB (MQTT AN 3.2.8): after '>' the input ends with Ctrl+Z (send)
# or Esc (cancel), at most 4096 B at a time. A lost Ctrl+Z leaves the
# module in '>' swallowing every AT -- Esc brings it back.
QMTPUB_MAX_B = 4096
CTRL_Z = b"\x1a"
PUB_PROMPT_S = 10
PUB_RESULT_S = 30              # <pkt_timeout> 5 s x <retry_times> 3 = 15 s


class Data(Sel):
    # ---------- TLS + MQTT ----------
    def tls_setup(self, ca_ufs):
        """SSL context 2. Sets EVERYTHING the measurement depends on --
        what is not set is inherited (pitfall 81). checkhost=1 checks the
        server name; session=0 because resumption does not work with
        Azure (measured, pitfall 81)."""
        self._ca = ca_ufs          # remembered for restore after CFUN
        for cmd in ('AT+QSSLCFG="cacert",2,"%s"' % ca_ufs,
                    'AT+QSSLCFG="seclevel",2,1',
                    'AT+QSSLCFG="sslversion",2,4',
                    'AT+QSSLCFG="ciphersuite",2,0xFFFF',
                    'AT+QSSLCFG="ignorelocaltime",2,0',
                    'AT+QSSLCFG="sni",2,1',
                    'AT+QSSLCFG="checkhost",2,1',
                    'AT+QSSLCFG="session",2,0'):
            self.at(cmd, expect=None)
        # a CLEAN session -- a subscription never
        # outlives its connection, C2D wait in the hub's queue until TTL --
        # and +QMTRECV with the payload length (MQTT AN 3.2.1); not
        # persistent, set before every QMTOPEN (here and after CFUN/revive)
        for cmd in ('AT+QMTCFG="version",0,4', 'AT+QMTCFG="pdpcid",0,1',
                    'AT+QMTCFG="ssl",0,1,2', 'AT+QMTCFG="keepalive",0,40',
                    'AT+QMTCFG="session",0,1', 'AT+QMTCFG="recv/mode",0,0,1'):
            self.at(cmd, expect=None)

    def upload_ca(self, local_path, ufs_name):
        data = open(local_path, "rb").read()
        r = self.at('AT+QFLST="%s"' % ufs_name, expect=None) or ""
        # only the +QFLST: line -- with the echo on (a module
        # after a restart) the answer carries the command with the name
        for ln in r.splitlines():
            ln = ln.strip()
            if ln.startswith("+QFLST:") and ufs_name in ln and \
                    (",%d" % len(data)) in ln.replace(" ", ""):
                return True
        self.at('AT+QFDEL="%s"' % ufs_name, expect=None)
        self._drain()
        self._write_all('AT+QFUPL="%s",%d,100\r' % (ufs_name, len(data)))
        if self.wait_urc("CONNECT", 10) is None:
            return False
        if self._write_all(data) != len(data):    # big writes truncate
            return False
        return self.wait_urc("+QFUPL:", 30) is not None

    def mqtt_close(self):
        """Close the MQTT client. Returns ticks_ms of the QMTCLOSE answer.
        With nothing open both commands ERROR at once (stop_on); the 2 s
        run-out only when something was really closed."""
        util.crumb("mqtt_close")
        self._drain()
        self._write_all("AT+QMTDISC=0\r")
        disc = self.wait_urc("+QMTDISC:", 15)
        self._drain()
        self._write_all("AT+QMTCLOSE=0\r")
        clos = self.wait_urc("+QMTCLOSE:", 15)
        t_close = time.ticks_ms()
        if disc is not None or clos is not None:
            self._sleep(2)
        return t_close

    def psm_recover(self):
        """The module stopped answering URCs -- CFUN cycle wakes it and
        applies a pending CPSMS=0. Returns True on success."""
        self.log("  module silent -> CFUN cycle (wake from PSM)")
        self.psm_disable()
        self.cfun_cycle()
        if self.wait_reg() is None:
            self.log("  wake failed: no registration")
            return False
        self.activate_pdp()
        return True

    def _log_bb(self, *a):
        """A line that must reach the black box (bb_tail of the
        next rescue) even outside a mode -- failed cycles A once
        left nothing there (pitfall 159)."""
        util.BB_FORCE[0] += 1
        try:
            self.log(*a)
        finally:
            util.BB_FORCE[0] -= 1

    @staticmethod
    def _urc_code(r):
        """+QMTOPEN: 0,-1 -> "-1"; +QMTCONN: 0,1,5 -> "1,5"."""
        if not r or "," not in r:
            return "?"
        return r.split(",", 1)[1].strip()[:12]

    def mqtt_connect(self, hub, device_id, username, sas, retries=3):
        """Returns timing dict or None. After a second <no URC> the module
        is woken once (a blind retry costs ~95 s). conn_why =
        why the LAST attempt failed (qmtopen:<code> / qmtopen:no_urc /
        qmtconn:<code> / qmtconn:no_urc), None after a success."""
        self.after_rdy()           # a restart since -> init first
        self.mqtt_close()          # clean a stuck client (pitfall 9)
        silent = 0
        woken = False
        self.conn_why = None
        for _ in range(retries):
            t0 = time.ticks_ms()
            util.crumb("qmtopen")
            self._drain()
            self._write_all('AT+QMTOPEN=0,"%s",8883\r' % hub)
            r = self.wait_urc("+QMTOPEN:", 120)
            t_open = time.ticks_diff(time.ticks_ms(), t0) / 1000
            if not (r and r.endswith(",0")):
                self.conn_why = "qmtopen:" + (self._urc_code(r) if r
                                              else "no_urc")
                self._log_bb("  QMTOPEN failed: %s" % (r or "<no URC>"))
                if r is None:
                    silent += 1
                self.mqtt_close()
                if silent >= 2 and not woken:
                    woken = True
                    self.psm_recover()
                continue
            self._phase("tls")
            t1 = time.ticks_ms()
            util.crumb("qmtconn")
            self._drain()
            self._write_all('AT+QMTCONN=0,"%s","%s","%s"\r' %
                            (device_id, username, sas))
            r = self.wait_urc("+QMTCONN:", 60)
            t_conn = time.ticks_diff(time.ticks_ms(), t1) / 1000
            if r and r.replace(" ", "").endswith("0,0,0"):
                self._phase("mqtt")
                return {"t_tls_s": round(t_open, 1), "t_mqtt_s": round(t_conn, 1)}
            self.conn_why = "qmtconn:" + (self._urc_code(r) if r
                                          else "no_urc")
            self._log_bb("  QMTCONN failed: %s -- %s"
                         % (r or "<no URC>", self.net_state()))
            if r is None:
                silent += 1
            self.mqtt_close()
            if silent >= 2 and not woken:
                woken = True
                self.psm_recover()
        return None

    def _pub_final(self, line):
        """+QMTPUB result 0 / 2 ends the wait; 1 = retransmission report."""
        r = pub_result(line)
        if r == 1:
            self.log("  QMTPUB retransmission: %s" % line)
        return r in (0, 2)

    def publish(self, msg_id, topic, payload_str):
        """QoS1 publish (MQTT AN 3.2.8). Returns the latency in ms (Ctrl+Z
        written -> PUBACK) or None; self.last_pub has why/size/times.
        The module can NEVER stay in '>': a payload over 4096 B is not
        sent at all, every failure after the prompt ends with Esc."""
        data = payload_str.encode() if isinstance(payload_str, str) \
            else payload_str
        n = len(data)
        lp = {"size_b": n, "why": "ok"}
        self.last_pub = lp
        if n > QMTPUB_MAX_B:
            lp["why"] = "too_big"
            self.log("!! publish: payload %d B > %d -- dropped"
                     % (n, QMTPUB_MAX_B))
            return None
        if CTRL_Z in data or ESC in data:
            lp["why"] = "bad_bytes"            # would end the input early
            self.log("!! publish: Ctrl+Z/Esc inside the payload -- dropped")
            return None
        t0 = time.ticks_ms()
        util.crumb("pub_prompt", msg_id)
        self._drain()
        self._write_all('AT+QMTPUB=0,%d,1,0,"%s"\r' % (msg_id, topic))
        if self.wait_urc(">", PUB_PROMPT_S) is None:
            lp["why"] = "no_prompt"
            self._esc()                  # a late '>' must not eat the next AT
            return None
        t1 = time.ticks_ms()
        lp["prompt_ms"] = time.ticks_diff(t1, t0)
        util.crumb("pub_write", msg_id)
        w = self._write_all(data + CTRL_Z)
        t2 = time.ticks_ms()
        lp["write_ms"] = time.ticks_diff(t2, t1)
        if w != n + 1:
            lp["why"] = "write_short"
            self._esc()
            return None
        util.crumb("pub_result", msg_id)
        r = self.wait_urc("+QMTPUB:", PUB_RESULT_S, accept=self._pub_final)
        lp["result_ms"] = time.ticks_diff(time.ticks_ms(), t2)
        res = pub_result(r) if r else None
        if res is None:
            lp["why"] = "no_result"
            self._esc()                  # harmless in command mode (bench t4)
            return None
        if res != 0:
            lp["why"] = "failed"
            return None
        return time.ticks_diff(time.ticks_ms(), t1)

    # ---------- real PSM sleep (mode B), power-off floor -----------------
    def pdp_ip(self, cid=1):
        """IP of the PDP context from AT+CGPADDR (AT manual, 3GPP 27.007),
        or None. E5: the same address after a PSM wake = no new attach
        (HW design 3.4.2: "remains registered ... no need to re-attach")."""
        v = self.payload(self.at("AT+CGPADDR=%d" % cid, wait=1.0,
                                 expect=None), "+CGPADDR:")
        if not v:
            return None
        p = [x.strip().strip('"') for x in v.split(",")]
        return p[1] if len(p) >= 2 and p[1] and p[1] != "0.0.0.0" else None

    def dns_probe(self, host, cid=1, timeout_s=20):
        """AT+QIDNSGIP (TCP/IP AN 2.3.14): OK, then +QIURC: "dnsgip",
        <result>,<IP_count>,<ttl> and one +QIURC: "dnsgip","<ip>" per
        address. The time to the header. Returns {"dns_ok", "dns_ms",
        "dns_n"[, "dns_err"]}."""
        tag = '+QIURC: "dnsgip"'
        st = {"a": 0}

        def line(x):
            if x == "ERROR" or "CME ERROR" in x:
                st["err"] = "error"
                return True
            if not x.startswith(tag):
                return False
            p = x.split(",")
            if "res" not in st and len(p) >= 4:
                try:
                    st["res"], st["n"] = int(p[1]), int(p[2])
                except ValueError:
                    st["err"] = "parse"
                    return True
                st["t"] = time.ticks_ms()
            elif len(p) == 2:
                st["a"] += 1
            return "res" in st and (st["res"] != 0 or st["a"] >= st["n"])
        self._drain()
        t0 = time.ticks_ms()
        self._write_all('AT+QIDNSGIP=%d,"%s"\r' % (cid, host))
        self.read_lines(line, timeout_s)
        out = {"dns_ok": st.get("res") == 0 and st.get("n", 0) > 0}
        if "t" in st:
            out["dns_ms"] = time.ticks_diff(st["t"], t0)
            out["dns_n"] = st["n"]
        if st.get("res"):
            out["dns_err"] = st["res"]
        elif "err" in st:
            out["dns_err"] = st["err"]
        elif "res" not in st:
            out["dns_err"] = "timeout"
        return out

    def ping_probe(self, host, n=3, each_s=4, cid=1):
        """AT+QPING (TCP/IP AN 2.3.11): one +QPING: 0,"<ip>",<bytes>,
        <ms>,<ttl> (or +QPING: <err>) per ping, then +QPING: <finresult>[,
        <sent>,<rcvd>,<lost>,<min>,<max>,<avg>]. Returns {"rtt_min_ms",
        "rtt_avg_ms", "rtt_max_ms", "rtt_lost", "rtt_sent"} or {"rtt_err"}."""
        st = {"k": 0}

        def line(x):
            if x == "ERROR" or "CME ERROR" in x:
                st["err"] = "error"
                return True
            if not x.startswith("+QPING:"):
                return False
            p = [v.strip().strip('"') for v in x[7:].split(",")]
            if len(p) == 7:
                try:
                    st["fin"] = [int(v) for v in p]
                except ValueError:
                    st["err"] = "parse"
                return True
            if len(p) == 1 and st["k"] >= n:
                st["err"] = p[0]                  # a final error code
                return True
            st["k"] += 1
            return False
        self._drain()
        self._write_all('AT+QPING=%d,"%s",%d,%d\r' % (cid, host, each_s, n))
        self.read_lines(line, n * each_s + 6)
        f = st.get("fin")
        if f and f[0] == 0:
            return {"rtt_sent": f[1], "rtt_lost": f[3], "rtt_min_ms": f[4],
                    "rtt_max_ms": f[5], "rtt_avg_ms": f[6]}
        if f:
            return {"rtt_err": f[0]}
        return {"rtt_err": st.get("err", "timeout")}

    def mqtt_sub(self, msg_id, topic, timeout_s=15):
        """AT+QMTSUB (MQTT AN 3.2.6) QoS 1 -> +QMTSUB: 0,<id>,<result>,
        <granted QoS>. True only for result 0 and QoS 0/1 (128 = refused)."""
        self._drain()
        self._write_all('AT+QMTSUB=0,%d,"%s",1\r' % (msg_id, topic))
        r = self.wait_urc("+QMTSUB:", timeout_s)
        try:
            p = [int(x) for x in r.split(":", 1)[1].split(",")]
        except Exception:
            return False
        return len(p) >= 3 and p[2] == 0 and (len(p) < 4 or p[3] in (0, 1))

    def urc_lines(self):
        """READ ONLY: complete lines waiting now (no AT is ever written --
        pitfall 75; a module in PSM has the UART disconnected anyway, HW
        design 6.4). The unfinished tail is kept for the next call."""
        d = self._rx_all()
        if not d:
            return []
        lines = (self._urc_tail + d.decode("utf-8", "ignore")).split("\n")
        self._urc_tail = lines.pop()[-URC_TAIL_B:]
        return [x.strip() for x in lines if x.strip()]
