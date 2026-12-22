# tx.py -- sending: publish, the pending queue, the batches.
# Role: Sender: send() (connect when needed, flush the queue first, the
#   PUBACK result; a failure goes to the queue), send_batch() (C / P: all
#   messages through the queue first), flush(); fit_payload() -- one
#   message fits one AT+QMTPUB (the black-box tails are cut first).
# Does not: build messages (report, mode_*), talk AT below MQTT (mdm_data).
# Public: Sender(modem), fit_payload, msg_type, is_close.
# Called by: app (one Sender in ctx["tx"]), mode_a (fit_payload).
import json
import time

import store
from mdm_data import QMTPUB_MAX_B
from report import DEVICE_ID, TOPIC, USERNAME, fail_msg
from secrets import HUB, SAS_TOKEN
from util import crumb, log


# One message must fit ONE AT+QMTPUB input (4096 B, MQTT AN 3.2.8). The
# black-box tails are cut first to stay under this budget.
MSG_BUDGET_B = 3900


# =========================================================================
#  SENDING
# =========================================================================
def fit_payload(msg):
    """JSON of msg within MSG_BUDGET_B. Only the black-box tails are
    cut (diagnostics; the measurement is the rest). Returns the string --
    still too big means publish() refuses it as too_big."""
    s = json.dumps(msg)
    if len(s) <= MSG_BUDGET_B:
        return s
    holders = [msg]
    if isinstance(msg.get("ops"), dict):
        holders.append(msg["ops"])
    for keep in (300, 100, 0):
        for h in holders:
            if isinstance(h.get("bb_tail"), str):
                h["bb_tail"] = h["bb_tail"][-keep:] if keep else ""
        s = json.dumps(msg)
        if len(s) <= MSG_BUDGET_B:
            break
    return s


def msg_type(payload):
    """The "type" of a JSON payload without parsing it (logs, reports)."""
    i = payload.find('"type"')
    if i < 0:
        return "?"
    j = payload.find('"', payload.find(":", i) + 1)
    k = payload.find('"', j + 1)
    return payload[j + 1:k] if 0 <= j < k else "?"


def is_close(line):
    """12.2 R4: a slot_close line of the queue."""
    return msg_type(line) == "slot_close"


class Sender:
    """MQTT publish + store & forward + counters (holds msg_id). Every
    publish is logged with its size and times; a message that cannot
    fit one AT+QMTPUB (4096 B) is reported, never stored or retried."""

    def __init__(self, modem):
        self.modem = modem
        self.msg_id = 1
        self.sent = 0
        self.failed = 0
        self.batches = 0              # batches of this boot (bid)
        self.ctx = None               # app: boots / seq for the bid
        self.keep_close = False       # R4: slot_close waits for cycle A

    def _next_id(self):
        self.msg_id = self.msg_id % 65535 + 1

    def _ok(self, plmn):
        """Data went through -- the only moment a network counts as working
        (registered and usable differ on roaming)."""
        self.sent += 1
        store.health_ok_publish()
        store.plmn_good_save(plmn)

    def _pub(self, payload, tag, i=1, n=1):
        """One publish + one log line. Returns (latency or None, why)."""
        t0 = time.ticks_ms()
        lat = self.modem.publish(self.msg_id, TOPIC, payload)
        lp = getattr(self.modem, "last_pub", None) or {}
        why = "ok" if lat is not None else lp.get("why", "failed")
        if lat is not None:
            self._next_id()
        log("tx %d/%d %s %d B -> %s (%d ms: prompt %s, write %s, result %s)"
            % (i, n, msg_type(payload), len(payload), why,
               time.ticks_diff(time.ticks_ms(), t0), lp.get("prompt_ms", "-"),
               lp.get("write_ms", "-"), lp.get("result_ms", "-")))
        return lat, why

    def _too_big_msg(self, payload, tag, plmn=None):
        return json.dumps(fail_msg(tag, {"plmn": plmn}, "msg_too_big",
                                   {"msg_type": msg_type(payload),
                                    "size_b": len(payload)}))

    def _keep(self, payload, tag, plmn=None):
        """Store for later -- unless it can never be sent (then its small
        report is stored instead)."""
        if len(payload) > QMTPUB_MAX_B:
            log("!! %s: %s of %d B can never be sent -- not stored"
                % (tag, msg_type(payload), len(payload)))
            payload = self._too_big_msg(payload, tag, plmn)
        store.pending_append(payload)

    def _failed(self, payload, why, tag, plmn=None, probe=False):
        """A publish failed: too big -> report it now (the connection is
        up); otherwise pending (not for probe messages)."""
        if why in ("too_big", "bad_bytes"):
            rep = self._too_big_msg(payload, tag, plmn)
            if self._pub(rep, tag)[0] is None:
                store.pending_append(rep)
            return
        if not probe:
            store.pending_append(payload)

    def flush(self, keep=None):
        """Send stored messages line by line, unsent go straight to .tmp
        (loading 200 messages at once would exhaust the heap). A line that
        can never be sent is reported and dropped (never stored). keep(line)
        True = the line stays queued unsent this time (12.2 R4: slot_close
        goes after the PUBACK of the telemetry)."""
        if keep is None and self.keep_close:
            keep = is_close             # not before the telemetry's PUBACK
        try:
            src = open(store.PENDING_FILE)
        except Exception:
            return 0
        tmp = store.PENDING_FILE + ".tmp"
        sent, kept = 0, 0
        try:
            with open(tmp, "w") as dst:
                for ln in src:
                    line = ln.strip()
                    if not line:
                        continue
                    if keep is not None and keep(line):
                        dst.write(line + "\n")
                        kept += 1
                        continue
                    lat, why = self._pub(line, "F")
                    if lat is not None:
                        sent += 1
                    elif why in ("too_big", "bad_bytes"):
                        rep = self._too_big_msg(line, "F")
                        if self._pub(rep, "F")[0] is None:
                            dst.write(rep + "\n")
                            kept += 1
                    else:
                        dst.write(line + "\n")
                        kept += 1
        except Exception as e:
            log("flush failed:", e)        # the original stays untouched
            return sent
        finally:
            src.close()
        from util import remove, replace_file
        if kept:
            replace_file(tmp, store.PENDING_FILE)
        else:
            remove(tmp)
            remove(store.PENDING_FILE)
        return sent

    def send(self, msg, tag, conn=None, flush=True, plmn=None, probe=False,
             hold=None, on_fail=None):
        """Message (dict or str) out. Returns (ok, info). On failure it goes
        to pending. probe=True = a data-path test (rescue): NOT stored.
        hold() runs right after a PUBACK, BEFORE the close
        (the connection and the RRC are still up); it never breaks the
        send. on_fail(why) -> the payload to store instead (a failed
        publish, the connection still open); never for too_big."""
        payload = msg if isinstance(msg, str) else fit_payload(msg)
        if plmn is None and isinstance(msg, dict):
            plmn = msg.get("plmn")
        if conn is None:
            conn = self.modem.mqtt_connect(HUB, DEVICE_ID, USERNAME, SAS_TOKEN)
        if conn is None:
            if probe:
                return False, None
            log("%s: MQTT unavailable -> store&forward" % tag)
            self._keep(payload, tag, plmn)
            self.failed += 1
            return False, None
        flushed = 0
        if flush:
            flushed = self.flush()
        lat, why = self._pub(payload, tag)
        self.last_why = None if lat is not None else why
        if lat is None:
            if on_fail is not None and not probe \
                    and why not in ("too_big", "bad_bytes"):
                try:
                    payload = on_fail(why) or payload
                except Exception as e:
                    log("%s: fail context: %r" % (tag, e))
            self._failed(payload, why, tag, plmn, probe)
            self.failed += 1
            ok = False
        else:
            ok = True
            ph = getattr(self.modem, "_phase", None)
            if ph is not None:
                ph("pub")               # R6: PUBACK (only while armed)
            self._ok(plmn)
            if hold is not None:
                try:
                    hold()
                except Exception as e:
                    log("%s: after the PUBACK: %r" % (tag, e))
        self.modem.mqtt_close()
        info = {"lat_ms": lat, "flushed": flushed}
        info.update(conn)
        return ok, info

    def send_batch(self, msgs, tag, plmn=None):
        """Several messages over ONE connection (a TLS handshake each would
        double the cost). Returns the number sent. Logged step by step
        : three watchdog resets once happened in this phase.

        the whole batch goes to pending.jsonl FIRST, every
        message with bid (boot-seq-n of this batch) and bi (index); what
        was published is removed at the end in one rewrite. A crash
        anywhere only delays the results (flush() in cycle A sends them);
        a duplicate (published, crash before the rewrite) is dropped by
        the bridge on (bid, bi)."""
        t0 = time.ticks_ms()
        self.batches += 1
        c = self.ctx or {}
        bid = "%s-%s-%d" % (c.get("boots", 0), c.get("seq", 0), self.batches)
        payloads, big = [], []
        for i, m in enumerate(msgs):
            if isinstance(m, dict):
                m["bid"], m["bi"] = bid, i
            p = m if isinstance(m, str) else fit_payload(m)
            if len(p) > QMTPUB_MAX_B:
                # never sendable: its small report takes the place
                log("!! %s: %s of %d B can never be sent -- reported instead"
                    % (tag, msg_type(p), len(p)))
                p = self._too_big_msg(p, tag, plmn)
                big.append(i)
            payloads.append(p)
        n = len(payloads)
        log("%s: sending %d messages (%s B), batch %s"
            % (tag, n, "+".join([str(len(p)) for p in payloads]), bid))
        crumb("batch_start", n)
        queued = store.pending_add_batch(payloads)
        if not queued:
            log("!! %s: batch NOT queued first -- a crash would lose it" % tag)
        crumb("batch_connect", n)
        conn = self.modem.mqtt_connect(HUB, DEVICE_ID, USERNAME, SAS_TOKEN)
        if conn is None:
            log("%s: MQTT unavailable -> %d messages wait in pending"
                % (tag, n))
            if not queued:
                for p in payloads:
                    self._keep(p, tag, plmn)
            self.failed += 1
            return 0
        log("%s: MQTT up (tls %s s, mqtt %s s)"
            % (tag, conn.get("t_tls_s"), conn.get("t_mqtt_s")))
        done, sent = [], 0
        for i, p in enumerate(payloads):
            crumb("batch_pub", ((i + 1) << 8) | (n & 0xFF))
            lat, why = self._pub(p, tag, i + 1, n)
            if lat is not None:
                done.append(p)
                sent += 0 if i in big else 1    # a report is not the message
            elif not queued:
                self._failed(p, why, tag, plmn)
        crumb("batch_close", len(done))
        self.modem.mqtt_close()
        if queued and done:
            store.pending_remove(done)
        if done:
            self._ok(plmn)
        log("%s: batch done, %d of %d sent in %d ms%s"
            % (tag, sent, n, time.ticks_diff(time.ticks_ms(), t0),
               "" if len(done) == n or not queued else
               ", %d wait in pending" % (n - len(done))))
        return sent
