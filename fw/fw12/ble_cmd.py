# ble_cmd.py -- the BLE commands, the button, the service between modes.
# Role: ble_command() (a table: word -> function; AT queries free, writes
#   only from the whitelist), the site label, the button (short = BLE
#   window, long = mode P), ble_setup(); the services the main loop runs
#   between the modes: BLE, URC reading, queued AT, revive, site message,
#   revive reports.
# Does not: wait for the modem in a command (AT work is queued).
# Public: ble_command, ble_setup, service_ble, service_urc, service_at,
#   service_revive, service_site, report_revives, button_event, HELP.
# Called by: app (tick() and the main loop).
import gc
import time

import board
import c_points
import config as cfg
import mode_g
import plan
import report
import store
import util
from report import FW_VER
from rescue import fmt_s
from rotation import STATE
from util import LOG_RING, log, mem_free, mem_free_gc, now_epoch


# =========================================================================
#  BLE -- commands (list in docs/BLE_prikazy.md)
# =========================================================================
# READ FREELY, WRITE ONLY FROM THE WHITELIST (all three are recoveries).
# A typo on a phone must not kill a node abroad (pitfall 59).
AT_WRITE_WHITELIST = ("AT+COPS=0", "AT+CPSMS=0", "AT+CEDRXS=0")
AT_DIAG = ("AT+COPS?", "AT+CEREG?", "AT+QIACT?", "AT+QNWINFO", "AT+QCSQ")


def at_allowed(cmd):
    """May this AT command run from BLE? Returns (True/False, reason)."""
    c = (cmd or "").strip()
    if not c.upper().startswith("AT"):
        return False, "not an AT command"
    if len(c) > 60:
        return False, "too long"
    up = c.upper()
    if up in [w.upper() for w in AT_WRITE_WHITELIST]:
        return True, "whitelist"
    if "=" in c:
        return False, "write not on whitelist"
    return True, "query"


HELP = ("h=help s=status w=where n=networks d=diagnostics "
        "p=profile c=ranges b=snapshot g=position f=forget profile "
        "t=rotate now r=COPS=0 x=rescue o=revive k=black box m=memory "
        "l=log q=BLE off site [name]=place label AT+...? = query") + (
            " nat=NAT probe" if getattr(cfg, "DL_IDLE", True) else "")


def ble_site(raw):
    """BLE "site" = the label, "site <name>" = a new one (a-z 0-9 -,
    max 24) -> health.json and a state_change why=site."""
    parts = raw.split(None, 1)
    if len(parts) == 1:
        return "site=%s" % store.site()
    name = parts[1].strip().lower()
    old = store.site_set(name)
    if old is None:
        return "REFUSED: site is a-z, 0-9, '-', 1-%d characters" % (
            store.SITE_MAX)
    STATE["site_msg"] = (old, name)
    log("SITE: %s -> %s" % (old, name))
    return "OK: site %s -> %s (state_change after the current action)" % (
        old, name)


def fz_txt(ctx):
    """Frozen modules / shadowed by the FS ("0/0" = the .mpy setup)."""
    fz = ctx.get("fz")
    if not fz:
        return "0/0"
    return "%d/%d" % (fz["n"], len(fz.get("shadow") or ()))


def ble_command(cmd, ctx, slot):
    """Phone command -> reply (string). NO command waits for the modem:
    AT work is scheduled between modes. "h", "site [name]", the words of
    COMMANDS, then "AT..." (read freely, write only the whitelist)."""
    c = (cmd or "").strip().lower()
    s = slot or {}
    if c in ("h", "?", "help"):
        return HELP
    if c == "site" or c.startswith("site "):
        return ble_site((cmd or "").strip())
    for words, fn in COMMANDS:
        if c in words:
            return fn(ctx, s)
    if (cmd or "").strip().upper().startswith("AT"):
        raw = (cmd or "").strip()
        ok, why = at_allowed(raw)
        if not ok:
            return "REFUSED (%s): allowed writes are %s" % (
                why, ", ".join(AT_WRITE_WHITELIST))
        STATE["at_req"] = [raw]
        return "OK: %s (%s) -- answer will be in the log" % (raw, why)
    return "unknown command %r (h = help)" % c[:16]


def _cmd_status(ctx, s):
    """s: one line of the node's state."""
    g = c_points.gates()
    return ("fw=%s up=%ds seq=%s pending=%d a_ok=%d a_fail=%d "
            "boot=%s boots_since_ok=%d silence=%s rescues=%d "
            "revives=%d pwrkey_wake=%s gates=%s/%s(%s) off=%s mem=%d "
            "gc=%d blk=%d site=%s sas=%s rdy=%s fz=%s"
            % (FW_VER, time.ticks_ms() // 1000, ctx.get("seq"),
               store.pending_count(), s.get("a_ok", 0), s.get("a_fail", 0),
               ctx.get("boots"), store.boots_since_ok(),
               fmt_s(store.silent_s()),
               STATE["rescues"], ctx.get("revives", 0),
               store.pwrkey_wake_ok(), g["level"],
               "open" if g["tau320"] else "closed", g.get("why", "-"),
               ",".join(STATE["disabled"]) or "-", mem_free(),
               mem_free_gc(), util.mem_max_blk(), store.site(),
               report.sas_days(),
               getattr(ctx.get("modem"), "mdm_rdy_n", "-"), fz_txt(ctx)))


def _cmd_where(ctx, s):
    """w: the slot, the network, what runs, the lock, the time to the
    rotation."""
    left = max(0, cfg.SLOT_S - int(plan.slot_age_s(s, time.ticks_ms())))
    return ("slot %s: %s (%s) / %s | running=%s | lock=%s | wanted=%s/%s | "
            "done=%s | rotation in %d s"
            % (s.get("idx"), s.get("plmn"), cfg.plmn_name(s.get("plmn")),
               s.get("rat"), STATE["doing"], s.get("pinned"),
               s.get("want_plmn"), s.get("want_rat"),
               ",".join(s.get("done", [])) or "-", left))


def _cmd_networks(ctx, s):
    """n: the profiled combos and their age."""
    v = store.probed()
    if not v:
        return "profiled: none"
    return "profiled: " + " ".join(
        ["%s(%s,%sh)" % (k, "ok" if e.get("ok") else "fail",
                         (now_epoch() - e.get("t", 0)) // 3600)
         for k, e in v.items()])


def _cmd_diag(ctx, s):
    """d: AT diagnostics queued (now in A / idle, else after the mode)."""
    STATE["at_req"] = list(AT_DIAG)
    return ("now: %s %s/%s pending=%d | %d AT queries run %s"
            % (STATE["doing"], s.get("plmn"), s.get("rat"),
               store.pending_count(), len(AT_DIAG),
               "now" if STATE["doing"] in ("A", "idle")
               else "after mode " + str(STATE["doing"])))


def _cmd_profile(ctx, s):
    """p: mode P after the current action."""
    plan.request_mode(s, "P")
    return "OK: mode P runs after the current action"


def _cmd_ranges(ctx, s):
    """c: mode C after the current action."""
    plan.request_mode(s, "C")
    return "OK: mode C (ranges) scheduled -- takes 8-20 min"


def _cmd_snapshot(ctx, s):
    """b: mode B after the current action."""
    plan.request_mode(s, "B")
    return "OK: mode B scheduled"


def _cmd_position(ctx, s):
    """g: mode G scheduled + the last position."""
    plan.request_mode(s, "G")
    g = mode_g.gnss_block()
    if not g:
        return "OK: position scheduled (no position yet)"
    src = (mode_g.GNSS_STATE.get("fix") or {}).get("src", "?")
    return "%.5f, %.5f (%s, age %ss) + new measurement scheduled" % (
        g["lat"], g["lon"], src, g.get("age_s", "?"))


def _cmd_nat(ctx, s):
    """nat: the NAT probe (12.2 R3) after the current action -- silences
    of 20-60 s, one C2D after each (by hand on two networks)."""
    plan.request_mode(s, "N")
    return "OK: NAT probe scheduled -- about 5 min, MQTT stays open"


def _cmd_forget(ctx, s):
    """f: the profile of the combo forgotten, P scheduled."""
    store.probed_forget(s.get("plmn"), s.get("rat"))
    plan.request_mode(s, "P")
    return "OK: profile %s/%s forgotten, mode P scheduled" % (
        s.get("plmn"), s.get("rat"))


def _cmd_rotate(ctx, s):
    """t: the slot ends now (rotation after the current action)."""
    s["t0"] = time.ticks_add(time.ticks_ms(), -cfg.SLOT_S * 1000)
    return "OK: rotation to the next combo after the current action"


def _cmd_rescue(ctx, s):
    """x: rescue stage 1 after the current action."""
    STATE["req_rescue"] = 1
    return "OK: rescue (stage 1) after the current action"


def _cmd_revive(ctx, s):
    """o: one revive between the modes (it may take ~60 s)."""
    # runs between modes (a revive may take ~60 s)
    STATE["revive_req"] = 1
    return "OK: revive after the current action (result in the log)"


def _cmd_blackbox(ctx, s):
    """k: the tail of the black box."""
    t = store.bb_tail(1500)
    return "black box: " + (t or "(empty)")


def _cmd_cops0(ctx, s):
    """r: AT+COPS=0 queued (automatic operator selection)."""
    STATE["at_req"] = ["AT+COPS=0"]
    return "OK: AT+COPS=0 (back to automatic operator selection)"


def _cmd_memory(ctx, s):
    """m: gc.collect() and the free memory."""
    before = mem_free()
    gc.collect()
    return "memory: %d -> %d B free" % (before, mem_free())


def _cmd_log(ctx, s):
    """l: resend the log ring over BLE."""
    r = LOG_RING[0]
    if r is None:
        return "log not available"
    r_sent = getattr(STATE["ble"], "_sent", 0)
    STATE["ble"]._sent = r.first
    return "OK: resending %d log lines" % (r_sent - r.first)


def _cmd_quiet(ctx, s):
    """q: BLE advertising off (the button opens it again)."""
    if STATE["ble"] is not None:
        STATE["ble"].stop()
    return "OK: advertising off (the button opens it again)"


# the commands (h and site above, AT... below): words -> function
COMMANDS = (
    (("s", "status"), _cmd_status),
    (("w", "where"), _cmd_where),
    (("n", "networks", "probed"), _cmd_networks),
    (("d", "diag"), _cmd_diag),
    (("p", "profile"), _cmd_profile),
    (("c", "ranges", "range"), _cmd_ranges),
    (("b", "snapshot"), _cmd_snapshot),
    (("g", "gnss", "position"), _cmd_position),
    (("f", "forget"), _cmd_forget),
    (("t", "rotate", "next"), _cmd_rotate),
    (("x", "rescue"), _cmd_rescue),
    (("o", "revive"), _cmd_revive),
    (("k", "blackbox"), _cmd_blackbox),
    (("r", "reset", "auto"), _cmd_cops0),
    (("m", "mem", "memory"), _cmd_memory),
    (("l", "log"), _cmd_log),
    (("q", "quiet"), _cmd_quiet),
    (("nat",), _cmd_nat),
)


def button_event(btn, st, now, long_ms=None):
    """Non-blocking press detection. Returns "short" / "long" / None."""
    if btn is None:
        return None
    if long_ms is None:
        long_ms = cfg.BUTTON_LONG_MS
    down = btn.value() == 0
    was = st.get("down", False)
    st["down"] = down
    if down and not was:
        st["t0"] = now
        return None
    if was and not down:
        held = time.ticks_diff(now, st.get("t0", now))
        if held < 50:
            return None                        # bounce
        return "long" if held >= long_ms else "short"
    return None


def ble_setup():
    """Start BLE when enabled. Returns BleLog or None; any failure means
    "no phone log", never a crashed node."""
    if not cfg.BLE_ENABLED:
        return None
    try:
        from ble_log import BleLog, LogRing, LogRingStatic
    except Exception as e:
        log("BLE: module unavailable (%s) -- continuing without it" % e)
        return None
    try:
        ring = LogRingStatic if getattr(cfg, "LOG_RING_STATIC", True) \
            else LogRing
        LOG_RING[0] = ring(cfg.BLE_LOG_LINES)
        ble = BleLog(LOG_RING[0], cfg.BLE_NAME, log)
    except Exception as e:
        log("BLE: start failed (%s) -- continuing without it" % e)
        LOG_RING[0] = None
        return None
    gc.collect()
    log("BLE on (%s), free memory %d B" % (cfg.BLE_NAME, mem_free()))
    if cfg.BLE_ADV_ON_BOOT:
        ble.start(cfg.BLE_WINDOW_S)
    return ble


def service_ble(ctx, slot, btn, btn_st):
    """Button and BLE. Called from the main loop and from tick(): one
    command per pass, no waiting."""
    ble = STATE["ble"]
    ev = button_event(btn, btn_st, time.ticks_ms())
    if ev:
        board.blink(1)                 # B7: 2A flashes (the kit has no LED)
    if ev == "long":
        # >= BUTTON_LONG_MS (5 s) -- P takes up to 17 min and
        # changes the network state; said in the log AND over BLE
        log("Button: long press (>= %d ms) -> mode P" % cfg.BUTTON_LONG_MS)
        plan.request_mode(slot, "P")
        if ble is not None:
            ble.send("button: long press -> mode P scheduled")
    elif ev == "short" and ble is not None:
        ble.start(cfg.BLE_WINDOW_S)
    if ble is None:
        return
    ble.poll()
    cmd = ble.take_cmd()
    if cmd is not None:
        try:
            reply = ble_command(cmd, ctx, slot)
        except Exception as e:
            reply = "command error: %s" % e
        log("BLE %r -> %s" % (cmd, reply))
        ble.send(reply)


def service_urc(ctx):
    """READ the UART between the modes (never write): every read
    books the URCs (At._rx_seen), so the RRC release after the TX of
    cycle A gets its real time -- conn.t_rel_s of the next telemetry."""
    try:
        ctx["modem"].urc_lines()
    except Exception:
        pass


def service_at(ctx):
    """AT queries from BLE, one per pass and only when the modem is free."""
    ble = STATE["ble"]
    if not STATE["at_req"] or STATE["doing"] not in ("A", "idle"):
        return
    one = STATE["at_req"].pop(0)
    ok_at, _why = at_allowed(one)
    if ok_at:
        r = ctx["modem"].at(one, wait=1.0, expect=None)
        line = "%s -> %s" % (one, (r or "<no answer>").strip().replace(
            chr(13) + chr(10), " | ")[:120])
    else:
        line = "%s -> REFUSED" % one
    log("BLE AT:", line)
    if ble is not None:
        ble.send(line)


def report_revives(ctx, slot):
    """Send "revive" messages for revives that happened (pending on
    failure). Any revive other than level 0 marks the module DEAF for the
    current rescue series."""
    for m in report.revive_msgs(ctx, slot):
        if m.get("level") != 0:
            STATE["deaf"] = True
        try:
            ctx["tx"].send(m, "V")
        except Exception as e:
            log("revive: message not sent (%s)" % e)


def service_site(ctx, slot):
    """The state_change of a new site label (BLE "site <name>")."""
    sm = STATE.pop("site_msg", None)
    if not sm:
        return
    m = report.base_msg(slot, "state_change")
    m.update({"why": "site", "site_from": sm[0],
              "plmn": slot.get("plmn") or "unknown",
              "rat": slot.get("rat") or "unknown"})
    try:
        ctx["tx"].send(m, "S")
    except Exception as e:
        log("site: message not sent (%s)" % e)


def service_revive(ctx, slot):
    """BLE "o": one revive between modes, reply with the result."""
    if not STATE.pop("revive_req", 0):
        return
    r = ctx["modem"].revive("ble")
    line = "revive: ok=%s level=%s rdy=%s cops=%s" % (
        r.get("ok"), r.get("level"), r.get("saw_rdy"), r.get("cops_kind"))
    log(line)
    if STATE["ble"] is not None:
        STATE["ble"].send(line)
