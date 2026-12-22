# c2d.py -- the downlink test "3 messages from the cloud" (SPEC_fw1105d D8,
# D8.1): a telemetry with dl_req {id, n} -> n cloud-to-device messages to the
# node, every attempt written to InfluxDB (measurement dl_tx), so a failure
# of the SENDER (RPi, Azure, throttling) is told apart from a failure of the
# network in the data.
#
# Facts (MS Learn "Understand IoT Hub C2D messaging", "quotas and
# throttling"): the service sends C2D over AMQP to /messages/devicebound
# (the IoT Hub REST service API has NO send operation -- checked 30. 10.
# 2026); Free / S1 accept 1.67 sends / s (else 429) -> DL_GAP_S >= 0.7 s;
# per-message expiry (ExpiryTimeUtc = AMQP absolute-expiry-time) -> a late
# message dies before the next hourly test instead of filling the queue
# (max 50). The application properties arrive URL-encoded in the MQTT topic
# of the node (dl_id, k, t_tx); the body is "dl_id=<id>;k=<k>;c=<crc32 hex
# of "<id>|<k>">".
#
# TRANSPORT (checked 30. 10. 2026): azure-iot-hub 2.7.0 needs uamqp, which
# is out of maintenance (its PyPI page: deprecation planned Q1 2025) and has
# no wheel for aarch64 (RPi 5) -> it would be compiled from source in
# python:3.12-slim. The bridge image already has azure-eventhub 5.11 with
# its pure-Python AMQP stack (azure.eventhub._pyamqp: SendClient,
# JWTTokenAuth, Message, Properties) -- used here. It is an INTERNAL module:
# the version is pinned in the Dockerfile (5.11.*) and AmqpSender is the
# only place that touches it.
#
# Secret: IOTHUB_SERVICE_CONN_STR (shared access policy "service") ONLY from
# the environment (.env on the RPi) -- never in the repository, a log line
# or a point. Without it the downlink is off and every dl_req writes one
# dl_tx point why=no_sender (the data say "sender off", not "network").
#
# FW 12.2 R3: dl_req {"mode": "idle" | "nat", "delay_s": d} asks for ONE
# more message (k = n + 1, property mode) d s after the last of the n
# (n may be 0 for "nat") -- a C2D that arrives after the node's RRC was
# released (paging), or after a silence of d s (the NAT of the APN). Its
# dl_tx point carries the field mode. An old firmware never sends mode.
#
# Self-test on the RPi (sends ONE message to the device, prints ok or the
# error, writes nothing):
#   docker exec bridge python c2d.py --test bg95-pico-01
import base64
import hashlib
import hmac
import os
import sys
import threading
import time
import urllib.parse
import uuid
import zlib

DL_N_MAX = 3
DL_GAP_S = 0.75                # >= 0.7 s: 1.67 C2D sends / s on Free / S1
DL_TTL_S = 600                 # expired before the next test (1 h per combo)
DL_FRESH_S = 120               # older telemetry = an Event Hub replay
DL_SEEN_MAX = 256              # (device, dl_id) already answered
DL_DELAY_MAX_S = 70            # R3: the longest delay_s honoured (nat 60 s)
DL_MODES = ("idle", "nat")
SAS_TTL_S = 3600
TOKEN_TYPE = b"servicebus.windows.net:sastoken"


def parse_conn_str(cs):
    """HostName=...;SharedAccessKeyName=...;SharedAccessKey=... -> dict."""
    out = {}
    for part in (cs or "").split(";"):
        if "=" in part:
            k, v = part.split("=", 1)
            out[k.strip()] = v.strip()
    return out


def sas_token(host, key_name, key_b64, ttl_s=SAS_TTL_S, now=None):
    """IoT Hub service SAS token (sr = the hub host). Returns (token,
    expires_on)."""
    exp = int((time.time() if now is None else now) + ttl_s)
    sr = urllib.parse.quote(host, safe="")
    sig = base64.b64encode(hmac.new(base64.b64decode(key_b64),
                                    ("%s\n%d" % (sr, exp)).encode(),
                                    hashlib.sha256).digest()).decode()
    tok = "SharedAccessSignature sr=%s&sig=%s&se=%d&skn=%s" % (
        sr, urllib.parse.quote(sig, safe=""), exp, key_name)
    return tok, exp


def body(dl_id, k):
    """The C2D body the node checks (fw/fw11/health.payload_ok)."""
    return "dl_id=%s;k=%s;c=%08x" % (
        dl_id, k, zlib.crc32(("%s|%s" % (dl_id, k)).encode()) & 0xFFFFFFFF)


def why_of(e):
    """An exception of the sender -> a short why for dl_tx."""
    s = "%s %s" % (type(e).__name__, e)
    low = s.lower()
    if "429" in s or "throttl" in low or "resourcelimit" in low:
        return "throttled"
    if "401" in s or "unauthorized" in low or "auth" in low:
        return "auth"
    if "devicenotfound" in low or "404" in s:
        return "device_not_found"
    if "timeout" in low:
        return "timeout"
    return type(e).__name__[:40]


class AmqpSender:
    """One AMQP link to /messages/devicebound for a batch (open, send n,
    close). azure.eventhub._pyamqp (see the header)."""

    def __init__(self, conn_str):
        c = parse_conn_str(conn_str)
        self.host = c.get("HostName")
        self.key_name = c.get("SharedAccessKeyName")
        self.key = c.get("SharedAccessKey")
        if not (self.host and self.key_name and self.key):
            raise ValueError("IOTHUB_SERVICE_CONN_STR incomplete")
        self.client = None

    def open(self):
        from azure.eventhub._pyamqp import SendClient
        from azure.eventhub._pyamqp.authentication import (AccessToken,
                                                           JWTTokenAuth)

        def get_token():
            return AccessToken(*sas_token(self.host, self.key_name, self.key))
        auth = JWTTokenAuth(self.host, self.host, get_token,
                            token_type=TOKEN_TYPE)
        self.client = SendClient(self.host,
                                 "amqps://%s/messages/devicebound" % self.host,
                                 auth=auth)
        self.client.open()

    def send(self, device_id, payload, props, ttl_s=DL_TTL_S):
        from azure.eventhub._pyamqp.message import Message, Properties
        exp_ms = int((time.time() + ttl_s) * 1000)
        m = Message(data=[payload.encode()],
                    properties=Properties(
                        message_id=str(uuid.uuid4()),
                        to="/devices/%s/messages/devicebound" % device_id,
                        absolute_expiry_time=exp_ms),
                    application_properties=dict(
                        (k, str(v)) for k, v in props.items()))
        self.client.send_message(m, timeout=15)

    def close(self):
        if self.client is not None:
            try:
                self.client.close()
            finally:
                self.client = None


class Downlink:
    """dl_req -> n C2D, DL_GAP_S apart, in a thread (the Event Hub callback
    must not block). write(point_dict) is the bridge's InfluxDB write of one
    dl_tx point; all the time functions are injectable for the tests."""

    def __init__(self, sender, write, now=time.time, sleep=time.sleep,
                 spawn=None, log=print):
        self.sender = sender
        self.write = write
        self.now = now
        self.sleep = sleep
        self.spawn = spawn or (lambda f, a: threading.Thread(
            target=f, args=a, daemon=True).start())
        self.log = log
        self.seen = []

    @classmethod
    def from_env(cls, write, log=print):
        cs = os.environ.get("IOTHUB_SERVICE_CONN_STR") or ""
        sender = None
        if cs:
            try:
                sender = AmqpSender(cs)
            except Exception as e:
                log("DL: sender not configured (%s) -- downlink off" % e)
        else:
            log("DL: no IOTHUB_SERVICE_CONN_STR -- downlink off (dl_tx "
                "why=no_sender)")
        return cls(sender, write, log=log)

    def handle(self, device_id, msg, ts_epoch=None):
        """A telemetry. True when a batch was started. Answered: a fresh
        message (not a replay), a dl_id not answered yet."""
        rq = msg.get("dl_req")
        if not isinstance(rq, dict) or rq.get("id") is None:
            return False
        if ts_epoch is not None and self.now() - ts_epoch > DL_FRESH_S:
            return False                      # an Event Hub replay
        key = (device_id, rq["id"])
        if key in self.seen:
            return False
        self.seen.append(key)
        del self.seen[:-DL_SEEN_MAX]
        mode = rq.get("mode") if rq.get("mode") in DL_MODES else None
        delay = None
        if mode is not None:
            try:
                delay = max(0.0, min(DL_DELAY_MAX_S, float(rq["delay_s"])))
            except (KeyError, TypeError, ValueError):
                mode = None
        n_raw = rq.get("n")
        if mode is not None and n_raw == 0:
            n = 0                             # nat: the delayed one only
        else:
            n = max(1, min(DL_N_MAX, int(n_raw or DL_N_MAX)))
        net = msg.get("net") or {}
        tags = {"plmn": net.get("oper") or msg.get("plmn") or "unknown",
                "rat": net.get("rat") or msg.get("rat") or "unknown"}
        self.spawn(self._run, (device_id, rq["id"], n, tags, mode, delay))
        return True

    def _point(self, device_id, dl_id, k, tags, ok, why, t_tx_ms, t_ms,
               mode=None):
        p = {"device": device_id, "dl_id": dl_id, "k": k, "ok": ok,
             "why": why, "t_tx_ms": t_tx_ms, "t_send_ms": t_ms}
        if mode is not None:
            p["mode"] = mode
        p.update(tags)
        try:
            self.write(p)
        except Exception as e:
            self.log("DL: dl_tx not written: %s" % e)

    def _one(self, device_id, dl_id, k, tags, mode=None):
        t0 = self.now()
        t_tx = int(t0 * 1000)
        props = {"dl_id": dl_id, "k": k, "t_tx": t_tx}
        if mode is not None:
            props["mode"] = mode
        try:
            self.sender.send(device_id, body(dl_id, k), props)
            ok, why = True, "ok"
        except Exception as e:
            ok, why = False, why_of(e)
        self._point(device_id, dl_id, k, tags, ok, why, t_tx,
                    int((self.now() - t0) * 1000), mode)

    def _run(self, device_id, dl_id, n, tags, mode=None, delay=None):
        if self.sender is None:
            self._point(device_id, dl_id, 0, tags, False, "no_sender",
                        int(self.now() * 1000), 0, mode)
            return
        try:
            self.sender.open()
        except Exception as e:
            why = why_of(e)
            self.log("DL: open failed (%s)" % why)
            for k in range(1, n + 1 + (mode is not None)):
                self._point(device_id, dl_id, k, tags, False, why,
                            int(self.now() * 1000), 0,
                            mode if k > n else None)
            return
        try:
            for k in range(1, n + 1):
                if k > 1:
                    self.sleep(DL_GAP_S)
                self._one(device_id, dl_id, k, tags)
            if mode is not None:
                self.sleep(delay)             # after the last one sent
                self._one(device_id, dl_id, n + 1, tags, mode)
            self.log("DL %s dl_id=%s: %d sent%s" % (
                device_id, dl_id, n, " + 1 %s after %.0f s" % (mode, delay)
                if mode else ""))
        finally:
            try:
                self.sender.close()
            except Exception:
                pass


def main(argv):
    if len(argv) >= 3 and argv[1] == "--test":
        s = AmqpSender(os.environ.get("IOTHUB_SERVICE_CONN_STR") or "")
        s.open()
        try:
            s.send(argv[2], "dl-selftest", {"dl_id": 0, "k": 0,
                                            "t_tx": int(time.time() * 1000)})
        finally:
            s.close()
        print("C2D self-test: sent to %s (look for +QMTRECV)" % argv[2])
        return 0
    print("usage: python c2d.py --test <device-id>")
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv))
