# -*- coding: utf-8 -*-
"""Excluded data sections (SPEC_fw1104 T2): exclusions.json is the ONE list
for the dashboards and the daily check.

    import exclusions
    ex = exclusions.load()
    q += exclusions.flux_filter(ex, "range_probe")   # dashboards, Flux
    exclusions.excluded(ex, "range_probe", t, plmn, rat)   # Python

A missing or broken file means "nothing excluded" -- and says so (the
daily check prints it), it never stops a check.
"""
import calendar
import io
import json
import os
import time

PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                    "exclusions.json")
MARK = "// @EXCLUSIONS"
ERROR = [None]


def load(path=PATH):
    """The list of entries; [] (and ERROR[0] set) when unreadable."""
    ERROR[0] = None
    try:
        with io.open(path, encoding="utf-8") as f:
            v = json.load(f).get("exclusions", [])
        return [e for e in v if isinstance(e, dict)
                and e.get("from") and e.get("to")]
    except Exception as e:
        ERROR[0] = "%s: %s" % (os.path.basename(path), e)
        return []


def _for(ex, measurement):
    return [e for e in ex if not measurement
            or measurement in (e.get("measurements") or [measurement])]


def flux_pred(ex, measurement=None):
    """Flux predicate TRUE for a row that is NOT excluded. A missing tag
    never excludes (exists guards: a null would drop the row)."""
    parts = []
    for e in _for(ex, measurement):
        c = ["r._time >= %s" % e["from"], "r._time <= %s" % e["to"]]
        for tag in ("plmn", "rat"):
            if e.get(tag):
                c.append('(exists r.%s and r.%s == "%s")'
                         % (tag, tag, e[tag]))
        parts.append("not (" + " and ".join(c) + ")")
    return " and ".join(parts) or "true"


def flux_filter(ex, measurement=None):
    """One pipe line with the marker (test_dashboards compares it with the
    JSON; check 23 skips it -- the PLMNs here are data, not a hard-coded
    network)."""
    return " |> filter(fn: (r) => %s) %s\n" % (flux_pred(ex, measurement),
                                                MARK)


def _epoch(t):
    try:
        return calendar.timegm(time.strptime(t[:19], "%Y-%m-%dT%H:%M:%S"))
    except (TypeError, ValueError):
        return None


def excluded(ex, measurement, t_iso, plmn=None, rat=None):
    """Python side of flux_pred(): is this row inside an exclusion?"""
    t = _epoch(t_iso)
    if t is None:
        return False
    for e in _for(ex, measurement):
        a, b = _epoch(e["from"]), _epoch(e["to"])
        if a is None or b is None or not (a <= t <= b):
            continue
        if e.get("plmn") and e["plmn"] != plmn:
            continue
        if e.get("rat") and e["rat"] != rat:
            continue
        return True
    return False
