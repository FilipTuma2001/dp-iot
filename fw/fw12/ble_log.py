# ble_log.py -- the log and the phone commands over BLE (Nordic UART).
# Role: BleLog: advertising for a window, one client, the log ring sent in
#   chunks (MTU 247 asked), a priority queue for replies, commands received
#   as GATT writes; LogRing: the bounded ring of log lines.
# Three hard rules: nothing waits for the client or blocks; buffers and
#   queues are bounded; a BLE failure never stops measuring.
# Does not: interpret the commands (ble_cmd).
# Public: BleLog(ring, name, log): start, stop, poll, send, take_cmd;
#   LogRing, LogRingStatic.
# Called by: ble_cmd (ble_setup, service_ble).
import struct
import time

# UUIDs must match EXACTLY or Bluefruit Connect will not list the device.
UART_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
UART_RX_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"   # write:  phone -> Pico
UART_TX_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"   # notify: Pico -> phone

_IRQ_CENTRAL_CONNECT = 1
_IRQ_CENTRAL_DISCONNECT = 2
_IRQ_GATTS_WRITE = 3
_IRQ_MTU_EXCHANGED = 21

_F_READ = 0x0002
_F_WRITE_NR = 0x0004
_F_WRITE = 0x0008
_F_NOTIFY = 0x0010

# Default ATT MTU is 23 B (20 B payload); raised after negotiation.
CHUNK_MIN = 20
MTU_WANTED = 247
# poll() runs often (also from tick()) -- a small batch is enough.
CHUNKS_PER_POLL = 6
# On overflow the OLDEST line is dropped (what happens now matters more).
OUT_MAX_LINES = 300


class LogRing:
    """Ring buffer of lines, bounded in lines and in characters. `first`
    + index is the line number, so a client knows what it missed."""

    def __init__(self, size=120, maxlen=140):
        self.size = size
        self.maxlen = maxlen
        self.buf = []
        self.first = 0            # number of the oldest line held

    def add(self, line):
        if len(line) > self.maxlen:
            line = line[:self.maxlen]
        self.buf.append(line)
        while len(self.buf) > self.size:
            del self.buf[0]
            self.first += 1

    def total(self):
        """Lines created since start (including overwritten ones)."""
        return self.first + len(self.buf)

    def since(self, n):
        """Lines from number n on. Returns (lines, new n)."""
        i = n - self.first
        if i < 0:
            i = 0
        return self.buf[i:], self.total()


_PACK_ERR = (TypeError, ValueError, getattr(struct, "error", TypeError))


class LogRingStatic:
    """The same ring in ONE preallocated bytearray (size slots of maxlen
    bytes) + a list of line lengths, so the log no longer cuts the heap
    into holes. add() allocates nothing on MicroPython: struct.pack_into
    with a fixed "<maxlen>s" copies the str (a read buffer there) and cuts
    it at maxlen without a slice object (mp_check runs it under
    micropython.heap_lock()). CPython packs bytes only -> encode() there.
    Interface of LogRing: add(), first, total(), since(n)."""

    def __init__(self, size=120, maxlen=140):
        self.size = size
        self.maxlen = maxlen
        self._fmt = "%ds" % maxlen
        self._b = bytearray(size * maxlen)
        self._mv = memoryview(self._b)
        self._len = [0] * size
        self._head = 0            # slot of the oldest line held
        self._n = 0               # lines held
        self.first = 0            # number of the oldest line held

    def add(self, line):
        if self._n < self.size:
            k = (self._head + self._n) % self.size
            self._n += 1
        else:
            k = self._head
            self._head = (self._head + 1) % self.size
            self.first += 1
        try:
            struct.pack_into(self._fmt, self._b, k * self.maxlen, line)
            m = len(line)
        except _PACK_ERR:                   # CPython: bytes only
            b = line.encode()
            struct.pack_into(self._fmt, self._b, k * self.maxlen, b)
            m = len(b)
        self._len[k] = m if m < self.maxlen else self.maxlen

    def total(self):
        """Lines created since start (including overwritten ones)."""
        return self.first + self._n

    def since(self, n):
        """Lines from number n on. Returns (lines, new n)."""
        i = n - self.first
        if i < 0:
            i = 0
        out = []
        for j in range(i, self._n):
            k = (self._head + j) % self.size
            a = k * self.maxlen
            out.append(bytes(self._mv[a:a + self._len[k]]).decode(
                "utf-8", "ignore"))
        return out, self.total()


def adv_payload(name, uuid_bytes=None):
    """Minimal advertising payload; 31 B hard limit. Flags + 128-bit UUID
    take 21 B, so the name goes into the scan response."""
    p = bytearray()
    p += bytes(bytearray([2, 0x01, 0x06]))          # flags: LE general disc.
    if uuid_bytes:
        b = bytes(uuid_bytes)                        # 16 B, little-endian
        p += bytes(bytearray([len(b) + 1, 0x07])) + b   # complete 128b UUID
    if name:
        n = name.encode()[:31 - len(p) - 2]
        p += bytes(bytearray([len(n) + 1, 0x09])) + n   # complete local name
    return bytes(p)


class BleLog:
    """NUS server over the ring buffer; every method is non-blocking."""

    def __init__(self, ring, name="iot-hc", log=print):
        import bluetooth
        self._bt = bluetooth
        self.ring = ring
        self.name = name
        self.log = log
        self.ble = bluetooth.BLE()
        self.ble.active(True)
        try:
            self.ble.config(mtu=MTU_WANTED)    # client may refuse; then 23 B
        except Exception:
            pass
        svc = (bluetooth.UUID(UART_SERVICE_UUID),
               ((bluetooth.UUID(UART_TX_UUID), _F_READ | _F_NOTIFY),
                (bluetooth.UUID(UART_RX_UUID), _F_WRITE | _F_WRITE_NR)))
        ((self._tx, self._rx),) = self.ble.gatts_register_services((svc,))
        self.ble.irq(self._irq)
        self._conn = None
        self._chunk = CHUNK_MIN
        self._sent = 0            # number of the last line sent
        self._out = []            # log line queue
        self._prio = []           # REPLY queue -- has priority over the log
        self._part = None         # rest of a partly sent line
        self._drop = 0            # lines dropped for a full queue
        self._cmds = []           # commands received from the phone
        self._rxbuf = ""
        self._until = None        # ticks_ms of advertising end (None = off)
        # advertising wanted (start() .. stop()); a disconnect restarts it
        # also for the endless window (an older firmware went invisible
        # after the first disconnect with BLE_WINDOW_S = 0)
        self._adv_on = False
        self._adv = adv_payload(None, bluetooth.UUID(UART_SERVICE_UUID))
        self._resp = adv_payload(name)

    # ---------- control ----------
    def start(self, window_s):
        """Advertise for window_s; an open window is extended. <= 0 means
        NO TIMEOUT (ticks_add wraps after days, so it is its own state)."""
        if window_s is None or window_s <= 0:
            self._until = None
        else:
            self._until = time.ticks_add(time.ticks_ms(), int(window_s * 1000))
        self._adv_on = True
        if self._conn is None:
            try:
                self.ble.gap_advertise(500000, adv_data=self._adv,
                                       resp_data=self._resp)
            except Exception as e:
                self.log("BLE: advertising failed:", e)
                return False
        self.log("BLE: window open %s (%s)"
                 % ("WITHOUT TIMEOUT" if self._until is None
                    else "for %d s" % window_s, self.name))
        return True

    def stop(self):
        """Stop advertising. An existing connection is kept."""
        self._until = None
        self._adv_on = False
        try:
            self.ble.gap_advertise(None)
        except Exception:
            pass


    # ---------- main loop ----------
    def poll(self):
        """Call from the main loop and tick(). Never blocks, never raises."""
        try:
            self._poll()
        except Exception as e:
            self.log("BLE: poll failed:", e)

    def _poll(self):
        if self._until is not None and self._conn is None and \
                time.ticks_diff(time.ticks_ms(), self._until) >= 0:
            self.log("BLE: window expired -> advertising stops")
            self.stop()
            return
        if self._conn is None:
            return
        # new lines only when the queue is empty (replies stay first)
        if not self._out and self._part is None:
            lines, self._sent = self.ring.since(self._sent)
            for ln in lines:
                self._push(self._out, ln)
        for _ in range(CHUNKS_PER_POLL):
            data = self._next_chunk()
            if data is None:
                return
            try:
                self.ble.gatts_notify(self._conn, self._tx, data)
            except Exception:
                # stack queue full -- try on the next pass
                self._part = data + (self._part or b"")
                return

    def _next_chunk(self):
        """Next chunk to send or None. REPLIES FIRST."""
        if self._part:
            d, self._part = self._part[:self._chunk], self._part[self._chunk:]
            return d
        src = self._prio if self._prio else self._out
        if not src:
            return None
        line = src.pop(0)
        b = (line + "\n").encode()
        d, rest = b[:self._chunk], b[self._chunk:]
        self._part = rest or None
        return d

    def _push(self, q, line):
        """Queue a line; on overflow drop the oldest."""
        q.append(line)
        while len(q) > OUT_MAX_LINES:
            del q[0]
            self._drop += 1

    def take_cmd(self):
        """A command received from the phone, or None. Never waits."""
        if not self._cmds:
            return None
        return self._cmds.pop(0)

    def send(self, text):
        """Reply to the client; priority queue, arrives at the next poll()."""
        self._push(self._prio, text)

    # ---------- internal ----------
    def _irq(self, event, data):
        # IRQ context: no print, no extra allocation, just store state.
        if event == _IRQ_CENTRAL_CONNECT:
            self._conn = data[0]
            self._out = []
            self._prio = []
            self._part = None
            self._chunk = CHUNK_MIN
            self._sent = self.ring.first      # dump the whole buffer once
        elif event == _IRQ_CENTRAL_DISCONNECT:
            self._conn = None
            self._out = []
            self._prio = []
            self._part = None
            if self._adv_on:
                try:
                    self.ble.gap_advertise(500000, adv_data=self._adv,
                                           resp_data=self._resp)
                except Exception:
                    pass
        elif event == _IRQ_MTU_EXCHANGED:
            try:
                mtu = data[1]
                self._chunk = max(CHUNK_MIN, min(int(mtu) - 3, 500))  # 3 B ATT
            except Exception:
                pass
        elif event == _IRQ_GATTS_WRITE:
            try:
                self._rxbuf += self.ble.gatts_read(self._rx).decode()
            except Exception:
                return
            while "\n" in self._rxbuf or "\r" in self._rxbuf:
                i = min([j for j in (self._rxbuf.find("\n"),
                                     self._rxbuf.find("\r")) if j >= 0])
                c, self._rxbuf = self._rxbuf[:i].strip(), self._rxbuf[i + 1:]
                if c and len(self._cmds) < 8:
                    self._cmds.append(c)
            if len(self._rxbuf) > 64:
                self._rxbuf = ""          # garbage input must not grow
