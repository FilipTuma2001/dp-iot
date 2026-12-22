# plan.py -- the slot planner (pure functions, fsm.py of FW 11 renamed).
# Role: the slot of one combo (new_slot), what runs next inside it
#   (next_mode: P > C > B > G > T, A always wins; N on request only),
#   after_mode() (12.2 R5: first_s); the rotation
#   of combos with its results; when P / B / G / C-redo are due; the
#   rescue stage from silence and boots; the config check.
# Does not: run anything or touch the modem / flash.
# Public: new_slot, slot_age_s, request_mode, next_mode, after_mode,
#   new_rotation, rotation_*, rescue_stage, profile_due, snapshot_due,
#   c_redo_due, gnss_due, check_config; MODE_ORDER.
# Called by: app, rotation, rescue, startup, ble_cmd.
import time


# Priority inside a slot. C runs inside P, alone only on request.
MODE_ORDER = ("P", "C", "B", "G", "T")     # T: 12.2 R2, after P and B


# =========================================================================
#  SLOT -- one stay on one (plmn, rat) combo
# =========================================================================
def new_slot(plmn, rat, now, interval_a_s, idx=0, in_table=True):
    """New slot; the first cycle A comes after a full interval (the meter
    was just reset, an immediate A would have an empty window)."""
    return {"plmn": plmn, "rat": rat, "t0": now, "idx": idx,
            "next_a": time.ticks_add(now, interval_a_s * 1000),
            "done": [],            # modes already run in this slot
            "req": [],             # manual requests (BLE, button)
            "a_ok": 0, "a_fail": 0,
            "reg_fail": 0,         # registration failures in a row
            "in_table": in_table}  # is (plmn, rat) in PLMN_RAT?


def slot_age_s(slot, now):
    return time.ticks_diff(now, slot.get("t0", now)) / 1000.0


def request_mode(slot, mode):
    """Manual request (BLE, button); bypasses the once-per-slot cap."""
    req = slot.setdefault("req", [])     # a BLE command may precede a slot
    if mode not in req:
        req.append(mode)


# =========================================================================
#  DECISION INSIDE A SLOT
# =========================================================================
def next_mode(now, slot, due, disabled=(), slot_s=7200, fail_limit=3,
              first_min_s=None):
    """What now: "rotate" | "P" | "C" | "B" | "G" | "A" | "idle".

    due       {"P","B","G"} -> bool, evaluated by the caller
    disabled  modes switched off after repeated crashes
    first_min_s  a first-round slot (slot["first"], no profile yet)
              rotates once P, B (or B not due) and one good A are done,
              but not before first_min_s
    Modes are optional, the main loop is not: when in doubt, telemetry wins."""
    # rotation is decided BETWEEN modes, never inside one
    if slot_age_s(slot, now) >= slot_s:
        return "rotate"
    if first_min_s is not None and slot.get("first") \
            and slot_age_s(slot, now) >= first_min_s \
            and "P" in slot["done"] and slot["a_ok"] >= 1 \
            and ("B" in slot["done"] or not due.get("B")) \
            and not slot["req"]:
        return "rotate"
    if fail_limit > 0 and slot["reg_fail"] >= fail_limit:
        return "rotate"
    # no successful A at all: rotating is cheaper than a restart
    if fail_limit > 0 and slot["a_ok"] == 0 and slot["a_fail"] >= fail_limit:
        return "rotate"
    for m in slot["req"]:
        if m not in disabled:
            return m
    for m in MODE_ORDER:
        if m == "C" and not due.get("C"):
            continue               # C runs inside P, on request, or again
            #                        after an interruption
        if m in disabled or m in slot["done"]:
            continue
        if due.get(m):
            return m
    if time.ticks_diff(now, slot["next_a"]) >= 0:
        return "A"
    return "idle"


def after_mode(slot, mode, now, interval_a_s, ok=True, first_s=None):
    """Advance the slot after a mode. A failed mode still counts towards
    the once-per-slot cap, otherwise it would loop and starve telemetry.
    first_s (12.2 R5): the next A after first_s, not a whole interval
    (slot["fast_a"] flags its short window)."""
    if mode in ("P", "B", "G", "C", "N", "T"):
        if mode not in slot["done"]:
            slot["done"].append(mode)
        if mode in slot["req"]:
            slot["req"].remove(mode)
        slot["next_a"] = time.ticks_add(now, (first_s or interval_a_s)
                                        * 1000)
        if first_s:
            slot["fast_a"] = True
        return slot
    if mode == "A":
        if ok is None:
            pass                   # skipped cycle: says nothing about the net
        elif ok:
            # success resets both counters (pitfalls 56, 57, 89)
            slot["a_ok"] += 1
            slot["reg_fail"] = 0
            slot["a_fail"] = 0
        else:
            slot["a_fail"] += 1
        slot["next_a"] = time.ticks_add(slot["next_a"], interval_a_s * 1000)
        # resync when late by more than one interval (no catching up)
        if time.ticks_diff(now, slot["next_a"]) > interval_a_s * 1000:
            slot["next_a"] = time.ticks_add(now, interval_a_s * 1000)
    return slot


def new_rotation(combos):
    """Outer loop state; i points to the combo being measured."""
    return {"combos": list(combos), "i": 0, "fails": {}, "round": 0}


def _key(k):
    return "%s/%s" % (k[0], k[1])


def rotation_blocked(rot, k, limit):
    return limit > 0 and rot["fails"].get(_key(k), 0) >= limit


def rotation_result(rot, k, ok):
    """Record whether measuring was possible (registration only, not a
    failed publish -- an Azure outage must not block every network)."""
    kk = _key(k)
    if ok:
        rot["fails"].pop(kk, None)
    else:
        rot["fails"][kk] = rot["fails"].get(kk, 0) + 1


def rotation_next(rot, limit=3, skip=()):
    """Next usable combo (plmn, rat, in_table). skip = "plmn/rat" keys to
    leave out (rat_absent for 7 days). When all are blocked the
    counters reset: "nowhere to go" must not mean "stop measuring". When
    everything is skipped: None (the caller decides)."""
    n = len(rot["combos"])
    live = [c for c in rot["combos"] if _key(c) not in skip]
    if not live:
        return None
    for k in range(1, n + 1):
        i = (rot["i"] + k) % n
        cand = rot["combos"][i]
        if _key(cand) in skip:
            continue
        if not rotation_blocked(rot, cand, limit):
            if i <= rot["i"]:
                rot["round"] += 1
            rot["i"] = i
            return cand
    rot["fails"] = {}
    rot["i"] = rot["combos"].index(live[0])
    rot["round"] += 1
    return live[0]


def rotation_current(rot):
    if not rot["combos"]:
        return None
    return rot["combos"][rot["i"] % len(rot["combos"])]


def rotation_find(rot, plmn, rat):
    """Point the rotation at a combo if listed (resume where the module is)."""
    for i, k in enumerate(rot["combos"]):
        if k[0] == plmn and k[1] == rat:
            rot["i"] = i
            return True
    return False


# =========================================================================
#  RESCUE -- stage from SILENCE and BOOT COUNT, not a RAM counter
# =========================================================================
# Ladder (rescue.rescue(), each stage verified BY A PUBLISH):
#   0 CPSMS=0 + CEDRXS=0 + cfun    3 back to plmn_good (manual)
#   1 + COPS=0                     4 + forget plmn_good and restart
#   2 + iotopmode=2 (both RATs)
def rescue_stage(silent_s, boots, limits):
    """How wide to reach: 0..4. limits = (t1..t4, b1..b4). The WORSE of
    both criteria wins (a boot loop has no long silence, a running silent
    node has no boots)."""
    t1, t2, t3, t4, b1, b2, b3, b4 = limits
    t = silent_s or 0
    b = boots or 0
    if t >= t4 or b >= b4:
        return 4
    if t >= t3 or b >= b3:
        return 3
    if t >= t2 or b >= b2:
        return 2
    if t >= t1 or b >= b1:
        return 1
    return 0


# =========================================================================
#  MODE DEADLINES -- pure computations
# =========================================================================
def profile_due(age_s_, ok, ttl_s, retry_s):
    """Profile due? age None = never or nonsense stamp -> measure."""
    if age_s_ is None:
        return True
    return age_s_ >= (ttl_s if ok else retry_s)


def snapshot_due(last_b_epoch, now_epoch_, interval_s):
    """Mode B deadline, per combo, in EPOCH (ticks_ms wraps after days)."""
    if not last_b_epoch:
        return True
    d = now_epoch_ - last_b_epoch
    return d < 0 or d >= interval_s


def c_redo_due(entry, now_epoch_, period_s):
    """An interrupted mode C is due again -- in the NEXT slot
    of its combo (the caller checks slot["done"]), a RETRY at most once per
    period_s. entry = store.c_redo()[key] or None."""
    if not entry:
        return False
    rt = entry.get("retry_t")
    if not rt:
        return True
    d = now_epoch_ - rt
    return d < 0 or d >= period_s


def gnss_due(last_try_epoch, fix_ok, now_epoch_, period_s):
    """Mode G once per period; a FAILURE does not shorten the period."""
    if not last_try_epoch:
        return True
    d = now_epoch_ - last_try_epoch
    if d < 0:
        return True
    return d >= period_s


def check_config(slot_s, interval_a_s, interval_b_s, p_duration_s=1800,
                 n_combos=1, act_requests=(), act_floor_s=0,
                 tau_requests=(), tau_ceil_s=None, tau_max_ok=True):
    """Configuration traps; returns warnings (empty = fine). Nothing
    "breaks", the node just stops measuring what it should -- so say it.
    The hard caps are checked here AND at every request."""
    v = []
    if slot_s < p_duration_s + 3 * interval_a_s:
        v.append("SLOT_S=%d s < duration(P)=%d s + 3x INTERVAL_A_S=%d s "
                 "-- mode P would starve telemetry"
                 % (slot_s, p_duration_s, interval_a_s))
    if interval_a_s <= 0:
        v.append("INTERVAL_A_S must be positive")
    if interval_b_s < slot_s:
        v.append("INTERVAL_B_S=%d s < SLOT_S=%d s -- mode B would run in "
                 "every slot" % (interval_b_s, slot_s))
    # B deadline is per combo, but a combo returns only after a full round
    rnd = slot_s * max(1, n_combos)
    if n_combos > 1 and interval_b_s <= rnd:
        v.append("INTERVAL_B_S=%d s is not longer than one rotation round "
                 "%d s (%d combos x %d s) -- B in EVERY slot, always at the "
                 "same time of day" % (interval_b_s, rnd, n_combos, slot_s))
    # the Active Time floor is checked in CODE, not only in a constant
    for a in act_requests:
        if a is None or a < act_floor_s:
            v.append("Active Time request %s s is below the floor %s s -- "
                     "the module could sleep before PSM is disabled"
                     % (a, act_floor_s))
    for t in tau_requests:
        if tau_ceil_s is not None and (t is None or t > tau_ceil_s):
            v.append("T3412 request %s s is above the cap %s s" % (t, tau_ceil_s))
    if not tau_max_ok:
        v.append("Active Time of the TAU-max ladder is below the floor -- "
                 "gates closed, mode_fail edges_unsafe")
    return v
