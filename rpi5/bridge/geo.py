# geo.py -- a position for every measuring point (SPEC_fw1001, ch. 4b).
#
# Two independent sources, one field in the database:
#
#   1) the "gnss" block of the payload   metres, but costs energy and sky view
#   2) net.cellid + net.tac              Google Geolocation API -- hundreds of
#                                        metres to km, but ZERO cellular data
#                                        and ZERO energy on the device
#
# The bridge translates, not the modem:
#   - cellular data: ~1 kB + a TLS handshake per query vs nothing
#   - the API key is safe on the RPi, not on a device in the field
#   - above all: cellid is in InfluxDB since the start, so switching the
#     translation on gives a position to ALL historical points too
#
# GNSS wins, it is two orders more precise. A point gets geo.lat, geo.lon,
# geo.acc_m and TWO TAGS:
#
#   geo_src       HOW the position was obtained: gnss / cell_cache / cell_api
#   geo_provider  WHO gave it:                   gnss / google / unwired / unknown
#
# geo_src alone is not enough. A static node asks once and then only reads
# the cache, so after the first query EVERY point says "cell_cache" -- and
# whether Google (~860 m) or Unwired (~15 km) stands behind it could not be
# told any more. That is why the provider is stored IN THE CACHE.
#
# Records from before FW 11.01 have no provider: they get "unknown". The
# cache is NOT dropped for that -- an empty cache means 144 queries a day.

import json
import os
import time

try:                                    # only for tests without a network
    from urllib.request import Request, urlopen
    from urllib.error import URLError, HTTPError
except ImportError:                     # pragma: no cover
    Request = urlopen = None
    URLError = HTTPError = Exception

GOOGLE_URL = "https://www.googleapis.com/geolocation/v1/geolocate?key=%s"

# How long to trust a cache record. A cell does not move; the TTL is more
# "in case Google improves its database".
CACHE_TTL_S = 90 * 24 * 3600
# A negative record (the API does not know the cell) is kept shorter -- the
# database grows. Without it an unknown cell would be queried 144x a day.
NEG_TTL_S = 7 * 24 * 3600
HTTP_TIMEOUT_S = 10

# A position less precise than this is DROPPED and counts as "not found".
#
# WHY: on 1. 9. 2026 Unwired Labs returned both Cat-M cells of VF CZ with
# +-76 700 m, i.e. the region -- the point lay near Brno, 15 km from the
# device. Google returned +-1045 m for a T-Mobile cell and missed by 860 m.
# BOTH providers report the accuracy HONESTLY, so it works as a filter.
# Without it the map would get a point that looks like a measurement and
# says only "somewhere in South Moravia" -- the considerIp trap of Google
# (pitfall 44). 5 km lets a cell fix in a town or the countryside through
# (hundreds of metres to a few km) and stops a regional one.
GEO_MAX_ACC_M = 5000


def plmn_split(plmn):
    """PLMN string -> (mcc, mnc), None for nonsense.

    The length decides the MNC length: "23003" is MCC 230 + MNC 3 (two
    digits), "310260" is MCC 310 + MNC 260 (three). A mix-up would query a
    completely different network."""
    if not plmn or not isinstance(plmn, str):
        return None
    p = plmn.strip()
    if not p.isdigit() or len(p) not in (5, 6):
        return None
    return int(p[:3]), int(p[3:])


def hexint(v):
    """TAC / CellID of AT+CEREG? are HEXADECIMAL ("A005", "102030").

    Google wants numbers. Without the conversion TAC 0 would be sent
    (int("A005") fails) or -- with an all-digit cellid -- a number an order
    off: "102030" is 102 030 decimal but 1 056 816 hex. Exactly such a
    silently accepted error would put the position in the wrong town."""
    if v is None:
        return None
    if isinstance(v, int):
        return v
    s = str(v).strip().strip('"')
    if not s:
        return None
    try:
        return int(s, 16)
    except ValueError:
        return None


class CellCache:
    """A persistent cache (plmn, tac, cellid) -> position.

    Persistent on purpose: a static node keeps the same cell, so without a
    cache 144 queries a day would go out and 10 000/month would not do.
    With it a few a month. A bridge restart must not drop it."""

    def __init__(self, path):
        self.path = path
        self.data = {}
        self.hits = 0
        self.misses = 0
        self.load()

    @staticmethod
    def key(plmn, tac, cellid):
        return "%s/%s/%s" % (plmn, tac, cellid)

    def load(self):
        try:
            with open(self.path) as f:
                d = json.load(f)
            if isinstance(d, dict):
                self.data = d
        except Exception:
            self.data = {}          # a missing or broken cache is no error

    def save(self):
        """Write through a temp file -- a crash in the middle must not empty
        the cache (the pending.jsonl lesson on the Pico, pitfall 23)."""
        tmp = self.path + ".tmp"
        try:
            with open(tmp, "w") as f:
                json.dump(self.data, f)
            os.replace(tmp, self.path)
        except Exception:
            pass                    # the cache is comfort, not data

    def get(self, plmn, tac, cellid, now=None):
        """Returns (record or None, "hit" / "neg" / "miss")."""
        e = self.data.get(self.key(plmn, tac, cellid))
        if not e:
            return None, "miss"
        now = time.time() if now is None else now
        ttl = NEG_TTL_S if e.get("found") is False else CACHE_TTL_S
        if now - e.get("ts", 0) > ttl:
            return None, "miss"
        self.hits += 1
        if e.get("found") is False:
            return None, "neg"
        return e, "hit"

    def put(self, plmn, tac, cellid, rec, now=None):
        """rec MUST carry the "provider" key -- who gave the position.

        Without it the origin is lost at the first write: a static node
        asks once and then reads the cache, so "who measured it" could not
        be told for ANY point -- ~860 m (Google) vs ~15 km (Unwired on a
        Cat-M cell of VF CZ, 1. 9. 2026)."""
        e = dict(rec or {})
        e["ts"] = time.time() if now is None else now
        e["found"] = bool(rec)
        self.data[self.key(plmn, tac, cellid)] = e
        self.save()


def google_fetch(url, body, timeout_s=HTTP_TIMEOUT_S):
    """The real API call. Separate, so a test can inject an imitation -- a
    test must not go to the internet nor need a key."""
    req = Request(url, data=json.dumps(body).encode(),
                  headers={"Content-Type": "application/json"})
    with urlopen(req, timeout=timeout_s) as r:
        return json.loads(r.read().decode())


# --- The second provider: Unwired Labs / OpenCelliD (FW 10.03) -------------
#
# Why at all: Google radioType "lte" is RIGHT for NB-IoT and Cat-M -- both
# are E-UTRAN with a 28-bit ECI (Google knows gsm, cdma, wcdma, lte, nr).
# The problem is NOT the protocol but the DATABASE COVERAGE: Google
# crowdsources it from phones, and NB-IoT / Cat-M cells often run on other
# carriers and tracking areas that a phone never joins (pitfall 44).
#
# OpenCelliD (run by Unwired Labs) targets IoT, contains LTE and can even be
# downloaded whole. It is a FALLBACK, tried only when Google does not know
# the cell.
UNWIRED_URL = "https://%s.unwiredlabs.com/v2/process.php"


def unwired_fetch(url, body, timeout_s=HTTP_TIMEOUT_S):
    """The real Unwired Labs call. Separate for tests, like google_fetch."""
    req = Request(url, data=json.dumps(body).encode(),
                  headers={"Content-Type": "application/json"})
    with urlopen(req, timeout=timeout_s) as r:
        return json.loads(r.read().decode())


class UnwiredProvider:
    """CellID translation through Unwired Labs / OpenCelliD.

    The body differs from Google: LAC/CID instead of locationAreaCode/cellId
    and the token in the body, not the URL. The answer has status "ok" and
    lat/lon/accuracy."""

    name = "cell_unwired"        # historical value of the geo_src tag (< 11.01)
    provider = "unwired"         # WHO gave the position -- tag geo_provider

    def __init__(self, token=None, region="eu1", fetch=None, log=print):
        self.token = token
        self.region = region
        self.fetch = fetch or unwired_fetch
        self.log = log
        self.calls = 0
        self.errors = 0

    def enabled(self):
        return bool(self.token)

    def locate(self, mcc, mnc, tac, cellid):
        """Returns a dict with lat/lon/acc_m, or None."""
        body = {"token": self.token, "radio": "lte", "mcc": mcc, "mnc": mnc,
                "cells": [{"lac": tac, "cid": cellid}], "address": 0}
        try:
            self.calls += 1
            r = self.fetch(UNWIRED_URL % self.region, body)
        except Exception as e:
            self.errors += 1
            self.log("GEO/unwired: query failed: %s" % e)
            return None
        if (r or {}).get("status") != "ok":
            return None
        try:
            return {"lat": float(r["lat"]), "lon": float(r["lon"]),
                    "acc_m": float(r.get("accuracy") or 0.0)}
        except (KeyError, TypeError, ValueError):
            return None


class Geolocator:
    """CellID -> position with a cache. Without a key it acts switched off.

    `fetch` is injectable for tests; in operation it is google_fetch."""

    def __init__(self, api_key=None, cache_path="geo_cache.json",
                 fetch=None, log=print, backup=None):
        self.api_key = api_key
        self.cache = CellCache(cache_path)
        self.fetch = fetch or google_fetch
        self.log = log
        # The backup provider (Unwired Labs / OpenCelliD), tried ONLY when
        # Google does not know the cell -- common for NB-IoT and Cat-M.
        self.backup = backup
        self.calls = 0
        self.errors = 0
        self._warned = False
        self._last_cell = None
        self._refreshed = set()     # cells whose one-off provider query ran

    def enabled(self):
        return bool(self.api_key) or bool(self.backup and self.backup.enabled())

    def _try_backup(self, plmn, mcc, mnc, tac_i, cell_i):
        """The backup when Google does not know the cell. Returns (position,
        source) or (None, "not_found"); the position carries "provider".

        HISTORICAL DATA: until FW 11.01 this branch returned the source
        "cell_unwired", so old points have that in geo_src. Since 11.01
        geo_src says HOW (gnss / cell_cache / cell_api) and geo_provider WHO.

        The negative cache record is written only HERE, when not even the
        backup knows the cell -- otherwise the backup would never be asked."""
        if self.backup and self.backup.enabled():
            rec = self.backup.locate(mcc, mnc, tac_i, cell_i)
            # the accuracy filter applies to the backup too -- above all to
            # it: 1. 9. 2026 Unwired returned +-76 700 m for both Cat-M cells
            # of VF CZ. "Found" does not mean "usable".
            if rec and not acc_ok(rec.get("acc_m")):
                self.log("GEO/%s: cell %s -> accuracy +-%.0f m worse than the "
                         "cap %d m -> taken as not found"
                         % (self.backup.name, cell_i, rec.get("acc_m") or 0,
                            GEO_MAX_ACC_M))
                rec = None
            if rec:
                rec["provider"] = self.backup.provider
                self.cache.put(plmn, tac_i, cell_i, rec)
                self.log("GEO: cell %s unknown to Google, known to %s -> "
                         "%.5f, %.5f (+-%.0f m)"
                         % (cell_i, self.backup.name, rec["lat"], rec["lon"],
                            rec.get("acc_m") or 0))
                return dict(rec), "cell_api"
        self.cache.put(plmn, tac_i, cell_i, None)
        return None, "not_found"

    def locate(self, plmn, tac, cellid):
        """Returns (dict with lat/lon/acc_m, source) or (None, reason).

        source: "cell_cache" | "cell_api"; reason: "no_key" | "bad_input" |
        "not_found" | "api_error"."""
        mccmnc = plmn_split(plmn)
        tac_i, cell_i = hexint(tac), hexint(cellid)
        if mccmnc is None or tac_i is None or cell_i is None:
            return None, "bad_input"

        rec, state = self.cache.get(plmn, tac_i, cell_i)
        if state == "hit" and not rec.get("provider"):
            # A record from before FW 11.01: a position, but not WHO gave it.
            # It does not fix itself -- a static node keeps the same cell,
            # never asks again and geo_provider stays "unknown" for ALL
            # points forever (~860 m Google vs ~15 km Unwired).
            #
            # One query per cell fixes it for good. The cache is NOT deleted
            # (empty = 144 queries a day) -- the record is set aside and when
            # the query fails or nobody knows the cell any more, the ORIGINAL
            # position returns. Overwriting a documented point with a
            # negative record because of one tag would lose data.
            key = self.cache.key(plmn, tac_i, cell_i)
            old = dict(rec)
            if key not in self._refreshed:
                self._refreshed.add(key)
                self.log("GEO: cell %s is cached without a provider (a record "
                         "from before FW 11.01) -> one-off query" % cell_i)
                self.cache.data.pop(key, None)
                new, source = self.locate(plmn, tac, cellid)
                if new:
                    return new, source
                # failure: restore the original record and mark it for good,
                # so the query does not repeat at every bridge restart
                old["provider"] = "unknown"
                self.cache.put(plmn, tac_i, cell_i, old)
                self.log("GEO: nobody knows cell %s any more -> the cached "
                         "position stays, provider unknown for good" % cell_i)
            return {"lat": old["lat"], "lon": old["lon"],
                    "acc_m": old.get("acc_m"),
                    "provider": "unknown"}, "cell_cache"
        if state == "hit":
            return {"lat": rec["lat"], "lon": rec["lon"],
                    "acc_m": rec.get("acc_m"),
                    "provider": rec.get("provider") or "unknown"}, "cell_cache"
        if state == "neg":
            return None, "not_found"

        if not self.enabled():
            if not self._warned:
                self._warned = True
                self.log("GEO: no GOOGLE_GEOLOCATION_KEY and no UNWIRED_TOKEN "
                         "-> CellID translation off (GNSS keeps working)")
            return None, "no_key"

        # A cell change is an event of its own -- a move or a reselection.
        cell = (plmn, tac_i, cell_i)
        if cell != self._last_cell:
            self._last_cell = cell
            self.log("GEO: new cell plmn=%s tac=%s(0x%s) cellid=%s(0x%s)"
                     % (plmn, tac_i, format(tac_i, "X"), cell_i,
                        format(cell_i, "X")))

        mcc, mnc = mccmnc
        if not self.api_key:
            # no Google -- straight to the backup
            return self._try_backup(plmn, mcc, mnc, tac_i, cell_i)
        # radioType MUST be at the top level. Inside cellTowers Google ignores
        # it and takes the cell as "Type UNKNOWN" -- checked 28. 8. 2026
        # (check_geo.py): without a top-level radioType the answer is 400
        # invalidRequest "Type UNKNOWN cell tower objects must have a
        # locationAreaCode field" (GSM semantics). A 404 then did not have to
        # mean "unknown cell" but "you ask nonsense". Kept in the cell object
        # too, per the newer documentation.
        body = {"considerIp": False,
                "radioType": "lte",
                "homeMobileCountryCode": mcc,
                "homeMobileNetworkCode": mnc,
                "cellTowers": [{"cellId": cell_i, "locationAreaCode": tac_i,
                                "mobileCountryCode": mcc,
                                "mobileNetworkCode": mnc,
                                "radioType": "lte"}]}
        try:
            self.calls += 1
            r = self.fetch(GOOGLE_URL % self.api_key, body)
        except HTTPError as e:
            # 404 = unknown cell. Not an error, an answer -- and it must be
            # remembered, or the same unknown cell is asked again and again.
            if getattr(e, "code", None) == 404:
                # common for NB-IoT/Cat-M -- only here the backup makes sense
                return self._try_backup(plmn, mcc, mnc, tac_i, cell_i)
            self.errors += 1
            self.log("GEO: HTTP error %s for cell %s"
                     % (getattr(e, "code", "?"), cell_i))
            return None, "api_error"
        except (URLError, Exception) as e:
            self.errors += 1
            self.log("GEO: query failed: %s" % e)
            return None, "api_error"

        loc = (r or {}).get("location") or {}
        if "lat" not in loc or "lng" not in loc:
            return self._try_backup(plmn, mcc, mnc, tac_i, cell_i)
        rec = {"lat": float(loc["lat"]), "lon": float(loc["lng"]),
               "acc_m": float(r.get("accuracy") or 0.0),
               "provider": "google"}
        if not acc_ok(rec["acc_m"]):
            self.log("GEO: cell %s -> accuracy +-%.0f m worse than the cap "
                     "%d m -> taken as not found"
                     % (cell_i, rec["acc_m"], GEO_MAX_ACC_M))
            return self._try_backup(plmn, mcc, mnc, tac_i, cell_i)
        self.cache.put(plmn, tac_i, cell_i, rec)
        self.log("GEO: cell %s -> %.5f, %.5f (+-%.0f m), %d queries in total"
                 % (cell_i, rec["lat"], rec["lon"], rec["acc_m"], self.calls))
        return dict(rec), "cell_api"


GNSS_MAX_AGE_S = 6 * 3600


def gnss_of(body):
    """The position of the payload gnss block, when valid.

    A missing fix means the block is NOT in the payload at all (a zero would
    be a position in the Gulf of Guinea). Checked anyway -- old data or a
    foreign sender can send anything."""
    g = body.get("gnss")
    if not isinstance(g, dict):
        return None
    try:
        lat, lon = float(g["lat"]), float(g["lon"])
    except (KeyError, TypeError, ValueError):
        return None
    if not (-90.0 <= lat <= 90.0) or not (-180.0 <= lon <= 180.0):
        return None
    if lat == 0.0 and lon == 0.0:
        return None                 # Gulf of Guinea = a missing fix, not a place
    # 11.05d D1: an old fix may be another place -- older than 6 h only when
    # the node says its serving cell confirms it (cell_ok); FW <= 11.05c
    # sent any age (the position of Brno would follow the node abroad)
    try:
        age = float(g.get("age_s") or 0)
    except (TypeError, ValueError):
        age = 0.0
    if age > GNSS_MAX_AGE_S and g.get("cell_ok") is not True:
        return None
    out = {"lat": lat, "lon": lon, "provider": "gnss"}
    for src, dst in (("hdop", "acc_m"),):
        if g.get(src) is not None:
            try:
                # HDOP is not metres; HDOP * 5 m is a rough accuracy estimate
                out[dst] = round(float(g[src]) * 5.0, 1)
            except (TypeError, ValueError):
                pass
    return out


def acc_ok(acc_m):
    """Is the position precise enough to make sense? Pure, no I/O.

    Zero or a missing value means "the provider gave no accuracy" -- that
    cannot be decided, so it passes."""
    try:
        a = float(acc_m or 0)
    except (TypeError, ValueError):
        return True
    return a <= 0 or a <= GEO_MAX_ACC_M


def cell_of(body):
    """(plmn, tac, cellid) of a message, None when any is missing."""
    net = body.get("net") or {}
    plmn = body.get("plmn") or net.get("oper")
    tac, cellid = net.get("tac"), net.get("cellid")
    if not plmn or tac in (None, "") or cellid in (None, ""):
        return None
    return plmn, tac, cellid


def locate_message(body, geo):
    """The decision of SPEC_fw1001: GNSS > cache > API > nothing.

    Returns (dict with lat/lon/acc_m or None, source), where source is
    "gnss" | "cell_cache" | "cell_api" | None."""
    g = gnss_of(body)
    if g is not None:
        return g, "gnss"
    if geo is None:
        return None, None
    cell = cell_of(body)
    if cell is None:
        return None, None
    pos, src = geo.locate(*cell)
    if pos is None:
        return None, None
    return pos, src
