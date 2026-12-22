# startup.py -- the start of the node: modem, silence, reset reason, checks.
# Role: the reset cause and reason (WDT, power, restart why, REPL stop), the
#   watchdog (armed after the first good A), start_modem() with the silent
#   module backoff and the mode_fail modem_silent, the resume lock, the
#   crash message of a watchdog reset, the config / limits checks.
# Does not: rescue (rescue) or plan (plan).
# Public: RESET_CAUSE, reset_cause, arm_wdt, wdt_tick, start_modem,
#   boot_seq_keep, resume_lock, crash_msg, reset_reason, start_checks,
#   P_DURATION_S.
# Called by: app.
import json
import time

import c_points
import c_run
import config as cfg
import plan
import report
import store
import timers
from report import FW_VER
from rescue import T_START, fmt_s, restart
from rotation import STATE
from util import log, nap


# Estimated duration of the longest mode (config check only):
# + 80 s for ACT_LOW (1-2 sleeping points on a combo with PSM, 40-80 s).
# + the reg_timeout pauses of one cluster in C.
P_DURATION_S = 2980 + c_run.C_REG_PAUSE_BUDGET_S

RESET_CAUSE = [None]


# =========================================================================
#  WATCHDOG -- armed WDT_BOOT_GRACE_S after start
# =========================================================================
def reset_cause():
    """Why the node restarted last. Returns (number, name)."""
    try:
        import machine
        c = machine.reset_cause()
    except Exception:
        return None, "unknown"
    names = {}
    for name in ("PWRON_RESET", "HARD_RESET", "WDT_RESET",
                 "DEEPSLEEP_RESET", "SOFT_RESET"):
        try:
            names[getattr(machine, name)] = name
        except AttributeError:
            pass
    return c, names.get(c, "?")


def arm_wdt(why="after the first successful cycle A"):
    """Arm the watchdog once (it cannot be disabled on the RP2350)."""
    if not cfg.WDT_ENABLED or STATE["wdt"] is not None \
            or STATE.get("wdt_off"):
        return
    try:
        from machine import WDT
        STATE["wdt"] = WDT(timeout=cfg.WDT_TIMEOUT_MS)
        log("Watchdog armed (%d ms) -- %s" % (cfg.WDT_TIMEOUT_MS, why))
    except Exception as e:
        STATE["wdt_off"] = True
        log("Watchdog unavailable (%s) -- continuing without it" % e)


def wdt_tick():
    """Feed the watchdog; arm it WDT_BOOT_GRACE_S after start. An older
    firmware waited for the first successful cycle A, so after a restart
    P, C or a rescue ran unguarded (16 h of silence once). The grace is
    the Thonny window for Ctrl+C after power-on."""
    w = STATE["wdt"]
    if w is None and T_START[0] is not None and time.ticks_diff(
            time.ticks_ms(), T_START[0]) >= cfg.WDT_BOOT_GRACE_S * 1000:
        arm_wdt("%d s after start" % cfg.WDT_BOOT_GRACE_S)
        w = STATE["wdt"]
    if w is not None:
        w.feed()


# =========================================================================
#  START
# =========================================================================
def modem_silent(armed):
    """The module does not answer AT. Wait by the backoff and restart.
    NEVER RETURNS. One mode_fail message instead of a thousand silent
    restarts (pitfall 70)."""
    backoff = store.silent_backoff_s(cfg.MODEM_SILENT_BACKOFF_S)
    st = store.silent_mark(backoff)
    t_silent = store.silent_s()
    log("Modem does not answer (%d. silent start) -- reset in %d s"
        % (st.get("n", 1), backoff))
    if not st.get("reported") and backoff >= cfg.MODEM_SILENT_REPORT_S:
        try:
            msg = report.fail_msg("init", {"plmn": None, "rat": None,
                                          "idx": 0},
                                 "modem_silent",
                                 {"boots": st.get("n"),
                                  "t_silent_s": t_silent,
                                  "silent_est": store.silent_est(),
                                  "backoff_s": backoff})
            if armed:
                msg["ops"]["armed"] = str(armed)[:40]
            store.pending_append(json.dumps(msg))
            store.silent_reported()
            log("Silence stored to pending as mode_fail/modem_silent")
        except Exception as e:
            log("modem_silent: message not stored:", e)
    restart("silent_backoff", wait_s=backoff)


def start_modem(modem, ctx, armed, first=True):
    """Bring the module up at start, or go to the silent backoff.
    Power.boot_up(): Esc -> AT -> 550 ms PWRKEY -> AT -> RESET_N 2.5 s ->
    RDY -> AT. Both findings go to the first telemetry (boot_ops).
    the pulses follow the budget (first = power-on start); a refused
    pulse means WAITING here with BLE running, never a restart."""
    while True:
        st = modem.boot_up(first)
        if st.get("stop") != "rate_limited":
            break
        wait = max(30, modem.pulse_wait_s())
        log("Start: module silent, pulse budget exhausted -- next try in "
            "%d s, no restart (S7)" % wait)
        ctx["boot_ops"]["revive_stop"] = "rate_limited"
        nap(wait)
    ctx["boot_ops"]["esc_ok"] = bool(st.get("esc_ok"))
    ctx["boot_ops"]["boot_reset_n"] = bool(st.get("reset_n"))
    if st.get("boot_seq") is not None:
        boot_seq_keep(st["boot_seq"])  # board 2A: before a silent backoff
    if not st.get("ok"):
        modem_silent(armed)            # backoff nap and reset inside
    return st


def boot_seq_keep(seq):
    """Board 2A (B4): the start sequence -> a boot_seq message in the
    queue (it goes with the first flush, after the RTC sync) and the zero
    of the current with the branch off -> calib.json (i0_ma)."""
    m = report.base_msg({"idx": 0}, "boot_seq")
    m.update(seq)
    m["plmn"], m["rat"] = "unknown", "unknown"
    log("boot_seq: %s" % json.dumps(seq))
    store.pending_append(json.dumps(m))
    if seq.get("i0_ma") is not None:
        store.calib_zero(cfg.BOARD_ID, cfg.SENSOR_ID, seq["i0_ma"])


def resume_lock(modem, plmn, rat):
    """A slot without a switch must be LOCKED like after
    enter_state() (after a watchdog reset COPS=0 once let mode C
    measure Vodafone on a "TMCZ Cat-M" slot). True = COPS? reads mode 1
    on plmn."""
    try:
        r = modem.lock_to(plmn, rat, 120)
    except Exception as e:
        log("resume: lock failed (%s)" % e)
        return False
    if r in ("ok", "locked"):
        log("Resume: locked on %s/%s (%s)" % (plmn, rat, r))
        return True
    log("Resume: lock on %s/%s -> %s -- full switch instead" % (plmn, rat, r))
    return False


def crash_msg(c, why):
    """The previous run ended by the WATCHDOG -- its last step."""
    m = report.base_msg({"idx": 0}, "crash")
    m.update({"step": c.get("step"), "step_code": c.get("step_code"),
              "mode": c.get("mode"), "detail": c.get("detail"),
              "up_s": c.get("up_s"), "reset_why": why,
              "bb_tail": store.bb_tail(700)})
    m["plmn"], m["rat"] = "unknown", "unknown"
    return m


def reset_reason(file_why, rc):
    """Why this boot happened. The file wins (a deliberate restart); else
    from reset_cause: power-on or -- since machine.reset() always writes
    the file -- the watchdog."""
    if file_why:
        return file_why
    try:
        import machine
        if rc == getattr(machine, "PWRON_RESET", 1):
            return "power"
        if rc == getattr(machine, "WDT_RESET", 3):
            return "wdt"
    except Exception:
        pass
    return "cause_%s" % rc


def start_checks(boots, h):
    """What must be checked before measuring starts."""
    rc, rc_name = reset_cause()
    RESET_CAUSE[0] = rc
    log("FW %s start, boot #%d, reset_cause=%s (%s)"
        % (FW_VER, boots, rc, rc_name))
    log("Networks listed: %d, home country combos: %s"
        % (len(cfg.PLMN_RAT), cfg.combos()))
    for v in plan.check_config(cfg.SLOT_S, cfg.INTERVAL_A_S,
                              cfg.INTERVAL_B_S, P_DURATION_S,
                              len(cfg.combos()),
                              c_points.act_requests(), c_points.ACT_FLOOR_S,
                              c_points.tau_requests(), timers.TAU_MAX_CEIL_S,
                              c_points.tau_max_safe()):
        log("NOTE: %s" % v)
    store.migrate_1105c()             # the old ACT_LOW skip (until 12.2)
    log("Mode C gates: %s, ACT_LOW %s"
        % (c_points.gates(), c_points.gate_act_low()))
    log("Health: silence %s boots_since_ok=%d last stage=%s"
        % (fmt_s(store.silent_s()), h.get("boots_since_ok"), h.get("stage")))
