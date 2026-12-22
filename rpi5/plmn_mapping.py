# -*- coding: utf-8 -*-
"""PLMN -> network name: ONE source of truth for all dashboards.

InfluxDB only knows the number (23003). The network name is in the
PLMN_RAT table of the firmware (fw/fw11/config.py) -- the rotation
scheduler keeps it, so a new network appears exactly there. This module
reads it from there and spreads it into the dashboards as a Grafana value
mapping, and (11.03) as a Flux dictionary on lines marked // @PLMN_NAMES.

WHY A GENERATOR AND NOT A MANUAL COPY (SPEC_dashboards_v2, ch. 1d): a
copy of the mapping in every panel means as many versions of the truth as
panels. In this project it ended six times with one copy fixed and the
others not. test_dashboards.py therefore compares against the generator
-- when someone adds a network to the firmware and forgets the
dashboards, the test fails.

    python rpi5/plmn_mapping.py            # write the mapping into dashboards
    python rpi5/plmn_mapping.py --kontrola # only say what would change

An unknown PLMN stays a number. On purpose: measuring unknown networks
is the point of the device and "23102" is more honest than an empty cell.
"""
import io
import json
import os
import re
import sys

BASE = os.path.dirname(os.path.abspath(__file__))
FW_CONFIG = os.path.join(BASE, os.pardir, "fw", "fw11", "config.py")

# Table columns carrying a PLMN. A fact about the SCHEMA (what each message
# sends), not about the data -- so it may be written here. "z" and "na"
# ("from", "to") are the columns of the merged operator-switch table.
PLMN_COLUMNS = ("plmn", "want_plmn", "plmn_from", "plmn_to", "oper",
                "net.oper", "plmn_expected", "z", "na")

FLUX_MARK = "// @PLMN_NAMES"
_FLUX_LINE = re.compile(r"^[^\n]*" + re.escape(FLUX_MARK) + r"[^\n]*$", re.M)


def load_table(path=None):
    """PLMN -> network name from the PLMN_RAT table of the firmware.

    The source is read, not imported: fw11/config.py is a MicroPython
    module that need not import on a PC."""
    path = path or FW_CONFIG
    try:
        with io.open(path, encoding="utf-8") as f:
            src = f.read()
    except IOError:
        return {}
    try:
        blk = src.split("PLMN_RAT = {", 1)[1].split("\n}", 1)[0]
    except IndexError:
        return {}
    tab = {}
    for plmn, name in re.findall(
            r'"(\d{5,6})"\s*:\s*\([^)]*\)\s*,\s*"([^"]+)"', blk):
        tab[plmn] = name
    return tab


def mapping_block(tab=None):
    """Table -> Grafana "mappings" (one block of type value). Sorted by
    PLMN, so the generator output is stable and the git diff readable."""
    tab = load_table() if tab is None else tab
    if not tab:
        return []
    opts = {}
    for i, plmn in enumerate(sorted(tab)):
        opts[plmn] = {"text": tab[plmn], "index": i}
    return [{"type": "value", "options": opts}]


def flux_names(tab=None):
    """Table -> the Flux line with the network-name dictionary (11.03, D6).

    A query that needs the network name (the "current network" tile, the
    name tile of the limits row) has a line marked // @PLMN_NAMES; the
    generator rewrites it with the whole dictionary. The name lives only in
    the firmware."""
    tab = load_table() if tab is None else tab
    if not tab:
        return "names = [:] " + FLUX_MARK
    body = ", ".join('"%s": "%s"' % (k, tab[k].replace('"', "'"))
                     for k in sorted(tab))
    return "names = [" + body + "] " + FLUX_MARK


def plmn_columns(panel):
    """Which PLMN columns a table panel really shows: a quoted column name
    ("plmn" in keep/pivot) or a record key (plmn: r.x in map()). The
    look-behind keeps want_plmn apart from plmn."""
    if panel.get("type") != "table":
        return set()          # a value mapping only makes sense in a table
    q = " ".join(t.get("query") or "" for t in panel.get("targets", []))
    # dashboard variables out: "${plmn:regex}" is a filter, not a column
    q = re.sub(r"\$\{[^}]*\}", "", q)
    out = set()
    for s in PLMN_COLUMNS:
        pat = r'(?:"%s"|(?<![A-Za-z0-9_.])%s\s*:)' % (re.escape(s),
                                                      re.escape(s))
        if re.search(pat, q):
            out.add(s)
    return out


def _override(panel, column):
    """Find or create the byName override of a column. Two overrides of
    the same column would override each other and one would vanish."""
    fc = panel.setdefault("fieldConfig", {})
    ovs = fc.setdefault("overrides", [])
    for o in ovs:
        m = o.get("matcher") or {}
        if m.get("id") == "byName" and m.get("options") == column:
            return o
    o = {"matcher": {"id": "byName", "options": column}, "properties": []}
    ovs.append(o)
    return o


def sync_flux(panel, line):
    """Rewrite the marked line in the panel queries. True = changed."""
    changed = False
    for t in panel.get("targets", []):
        q = t.get("query") or ""
        if FLUX_MARK not in q:
            continue
        new = _FLUX_LINE.sub(line, q)
        if new != q:
            t["query"] = new
            changed = True
    return changed


def sync_panel(panel, blk, line=None):
    """Returns True when the panel changed."""
    changed = False
    if line is not None and sync_flux(panel, line):
        changed = True
    for column in sorted(plmn_columns(panel)):
        o = _override(panel, column)
        props = o.setdefault("properties", [])
        old = [p for p in props if p.get("id") == "mappings"]
        if old and old[0].get("value") == blk:
            continue
        for p in old:
            props.remove(p)
        props.append({"id": "mappings", "value": blk})
        changed = True
    return changed


def sync_file(path, blk, write=True, line=None):
    with io.open(path, encoding="utf-8") as f:
        d = json.load(f)
    changed = [p.get("title") for p in d.get("panels", [])
               if sync_panel(p, blk, line)]
    if changed and write:
        # The format follows the original (indent 2, LF, UTF-8 unescaped),
        # otherwise the format would flip back and forth in the diff.
        with io.open(path, "w", encoding="utf-8", newline="\n") as f:
            json.dump(d, f, ensure_ascii=False, indent=2)
    return changed


def main(argv):
    write = "--kontrola" not in argv
    tab = load_table()
    if not tab:
        print("ERROR: the PLMN_RAT table could not be read from %s" % FW_CONFIG)
        return 2
    blk = mapping_block(tab)
    line = flux_names(tab)
    print("source: %s (%d networks)" % (FW_CONFIG, len(tab)))
    total = 0
    for fn in sorted(os.listdir(BASE)):
        if not (fn.startswith("dashboard_") and fn.endswith(".json")):
            continue
        changed = sync_file(os.path.join(BASE, fn), blk, write, line)
        total += len(changed)
        print("  %-28s %s" % (fn, ", ".join(changed) if changed
                              else "unchanged"))
    if not write and total:
        print("\nSTALE: %d panels have another mapping than the firmware"
              % total)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
