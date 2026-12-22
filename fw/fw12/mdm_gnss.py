# mdm_gnss.py -- class Gnss(Probe): GNSS, XTRA and QuecLocator.
# Role: the GNSS engine on / off / state, a fix, the sky report, gpsOneXTRA
#   status / enable / download, the cell position (AT+QLBS).
# Does not: decide when G runs or watch the GNSS leak (mode_g).
# Public: class Gnss.
# Called by: bg95 (class BG95(Gnss)).
import time

from mdm_probe import Probe


# C/N0 above which a navigation message can be decoded.
STRONG_CN0 = 30


class Gnss(Probe):
    # ---------- GNSS ----------
    def gnss_on(self, config=None):
        """Start the GNSS receiver. Returns True on success ("504" = already
        running). It draws tens of mA -- only for the fix."""
        if config is not None:
            self.at('AT+QGPSCFG="gnssconfig",%d' % config, expect=None)
        r = self.at("AT+QGPS=1", wait=1.0, expect=None) or ""
        return "OK" in r or "504" in r

    def gnss_state(self):
        """AT+QGPS? (GNSS AN 2.2.2): 1 on, 0 off, None unknown (300 ms)."""
        v = self.payload(self.at("AT+QGPS?", wait=0.3, expect=None),
                         "+QGPS:")
        try:
            return int(v.strip()) if v is not None else None
        except ValueError:
            return None

    def gnss_off(self, tries=3):
        """AT+QGPSEND, then AT+QGPS? until +QGPS: 0 (max `tries`, 1 s
        apart; pitfall 147): the engine once ran 1.7 h after
        QGPSEND -- with an expired XTRA the module downloads it and starts
        GNSS by itself (GNSS AN 3.5.3). Returns {"off_ok", "off_tries"}."""
        self.at("AT+QGPSEND", wait=1.0, expect=None)
        n, st = 0, None
        while n < tries:
            n += 1
            st = self.gnss_state()
            if st == 0:
                break
            if n < tries:
                self._sleep(1)
        return {"off_ok": st == 0, "off_tries": n}

    def gnss_fix(self, timeout_s=120, step_s=5):
        """Wait for a fix. Returns {lat, lon, alt_m, hdop, sats, t_fix_s} or
        None on timeout (never wait forever).
        +QGPSLOC: <UTC>,<lat>,<lon>,<hdop>,<alt>,<fix>,<cog>,<spkm>,<spkn>,
                  <date>,<nsat>"""
        t0 = time.ticks_ms()
        while True:
            v = self.payload(self.at("AT+QGPSLOC=2", wait=1.5, expect=None),
                             "+QGPSLOC:")
            if v:
                p = [x.strip().strip('"') for x in v.split(",")]
                try:
                    out = {"lat": float(p[1]), "lon": float(p[2]),
                           "hdop": float(p[3]), "alt_m": round(float(p[4]), 1)}
                except (IndexError, ValueError):
                    out = None
                if out:
                    if len(p) >= 11:
                        try:
                            out["sats"] = int(p[10])
                        except ValueError:
                            pass
                    out["t_fix_s"] = round(
                        time.ticks_diff(time.ticks_ms(), t0) / 1000, 1)
                    return out
            if time.ticks_diff(time.ticks_ms(), t0) >= timeout_s * 1000:
                return None
            self._sleep(step_s)

    # ---------- gpsOneXTRA and sky diagnostics (GNSS AN V1.2) ----------
    def xtra_status(self):
        """XTRA state from AT+QGPSXTRADATA? (GNSS AN 2.2.9):
            +QGPSXTRADATA: <XTRA_data_durtime>,<injected_datatime>
        durtime = VALIDITY PERIOD of the file in minutes (1440/4320/10080),
        injected_datatime = START of the validity ("YYYY/MM/DD,hh:mm:ss").
        (An older firmware read durtime as "minutes left" -> xtra_age_h was
        always 0.)
        Returns {"dur_min", "left_min", "age_h"}; left/age need a synced
        RTC and are missing otherwise. {} = no answer."""
        r = self.at("AT+QGPSXTRADATA?", wait=1.0, expect=None)
        v = self.payload(r, "+QGPSXTRADATA:")
        if not v:
            return {}
        out = {}
        try:
            dur, rest = v.split(",", 1)
            out["dur_min"] = int(dur.strip())
            d, t = rest.strip().strip('"').split(",")[:2]
            y, mo, dd = [int(x) for x in d.split("/")]
            hh, mm, ss = [int(x) for x in t.split(":")]
            start = time.mktime((y, mo, dd, hh, mm, ss, 0, 0))
            now = time.time()
            if y >= 2020 and time.localtime(now)[0] >= 2025:
                age_s = now - start
                out["age_h"] = round(max(0, age_s) / 3600.0, 1)
                out["left_min"] = int(out["dur_min"] - age_s / 60)
        except (ValueError, IndexError):
            pass
        return out

    def xtra_enable(self, on=True, file_size=None):
        """Enable/disable gpsOneXTRA; written only when different (NVM,
        takes effect after a module restart). True = changed."""
        want = 1 if on else 0
        v = self.payload(self.at("AT+QGPSXTRA?", wait=1.0, expect=None),
                         "+QGPSXTRA:")
        cur = None
        if v:
            try:
                cur = int(v.split(",")[0].strip())
            except (ValueError, IndexError):
                cur = None
        if file_size is not None:
            self.at('AT+QGPSCFG="xtrafilesize",%d' % file_size, expect=None)
        if cur == want:
            return False
        self.log("  XTRA: %s -> %s (effective after module restart)"
                 % (cur, want))
        self.at("AT+QGPSXTRA=%d" % want, wait=1.0, expect=None)
        return True

    def xtra_download(self, timeout_s=45):
        """Download the XTRA file. Returns the xtra_status() dict after it.
        The module has its OWN 35 s timer and silently starts GNSS without
        XTRA when late, so the result is checked by a query."""
        t0 = time.ticks_ms()
        self.at('AT+QGPSCFG="xtra_download",1', wait=1.0, expect=None)
        r = self.wait_urc("+QGPSURC:", timeout_s)
        err = None
        if r and "XTRA_DL" in r:
            try:
                err = int(r.rsplit(",", 1)[-1].strip())
            except ValueError:
                err = None
        # what happened goes to the gnss message
        self.last_xtra_dl = {"urc": "ok" if r and err in (0, None) else
                             (None if r is None else "err"),
                             "err": err,
                             "t_s": round(time.ticks_diff(time.ticks_ms(),
                                                          t0) / 1000.0, 1)}
        st = self.xtra_status()
        if err not in (0, None):
            self.log("  XTRA: download failed (+QGPSURC XTRA_DL,%s)" % err)
        elif r is None:
            self.log("  XTRA: no URC within %d s; status %s" % (timeout_s, st))
        return st

    def gnss_sky(self):
        """What the antenna sees: {sats_view, sats_tracked, sats_strong,
        best_cn0} from GSV (available BEFORE a fix). Visible counts are
        SUMMED over constellations; sats_strong is the deciding value."""
        resp = self.at('AT+QGPSGNMEA="GSV"', wait=1.5, expect=None)
        per_const, snrs = {}, []
        for line in (resp or "").replace("\r", "\n").split("\n"):
            if "GSV" not in line:
                continue
            body = line.split("$", 1)[-1].split("*")[0]
            p = body.split(",")
            if len(p) < 4:
                continue
            const = p[0][:2].upper()          # "GP", "GL", "GA", "GB"
            try:
                v = int(p[3])
            except ValueError:
                v = 0
            if v > per_const.get(const, 0):
                per_const[const] = v
            for i in range(4, len(p) - 3, 4):  # empty C/N0 = not tracked
                v = p[i + 3].strip()
                if v.isdigit():
                    snrs.append(int(v))
        return {"sats_view": sum(per_const.values()),
                "sats_tracked": len(snrs),
                "sats_strong": len([x for x in snrs if x >= STRONG_CN0]),
                "best_cn0": max(snrs) if snrs else 0}

    # ---------- QuecLocator (cell position, fallback of mode G) ----------
    def qlbs_token(self, token=None):
        """Read or set the QuecLocator token (persistent). Returns the token
        (asterisks when set) or None."""
        if token:
            self.at('AT+QLBSCFG="token","%s"' % token, wait=1.0, expect=None)
        v = self.payload(self.at('AT+QLBSCFG="token"', wait=1.0, expect=None),
                         '+QLBSCFG: "token",')
        if v is None:
            return None
        v = v.strip().strip('"')
        return v or None

    def qlbs(self, timeout_s=60, token=None):
        """Position from the cell network (QuecLocator). Returns a dict,
        never None; src="qlbs" keeps it apart from GNSS. Needs an active
        PDP context (HTTP to www.queclocator.com)."""
        t = self.qlbs_token(token)
        if not t:
            self.log("  QLBS: no token -> service not tried")
            return {"why": "no_token"}
        self.at('AT+QLBSCFG="asynch",0', wait=1.0, expect=None)
        self.at('AT+QLBSCFG="latorder",1', wait=1.0, expect=None)
        self.at('AT+QLBSCFG="timeout",%d' % max(10, min(120, int(timeout_s))),
                wait=1.0, expect=None)
        t0 = time.ticks_ms()
        r = self.at_long("AT+QLBS", timeout_s + 10)
        v = self.payload(r, "+QLBS:")
        if v is None:
            line = self.wait_urc("+QLBS:", 10)   # some FW answer as URC
            v = line[6:].strip() if line else None
        dt = round(time.ticks_diff(time.ticks_ms(), t0) / 1000, 1)
        if not v:
            self.log("  QLBS: no answer in %.1f s" % dt)
            return {"why": "no_reply", "t_s": dt}
        p = [x.strip().strip('"') for x in v.split(",")]
        try:
            code = int(p[0])
        except (ValueError, IndexError):
            return {"why": "bad_reply", "t_s": dt}
        if code != 0 or len(p) < 3:
            # 10000 not found, 10002 unknown token, 10004/10008 daily limit
            self.log("  QLBS: error %d in %.1f s" % (code, dt))
            return {"why": "err_%d" % code, "t_s": dt}
        try:
            lat, lon = float(p[1]), float(p[2])
        except ValueError:
            return {"why": "bad_coords", "t_s": dt}
        out = {"lat": round(lat, 6), "lon": round(lon, 6), "src": "qlbs",
               "t_s": dt}
        self.log("  QLBS: %.5f, %.5f in %.1f s" % (lat, lon, dt))
        return out
