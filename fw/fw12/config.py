# config.py -- everything that depends on the SIM, the operator, the site.
# Role: the network list (PLMN -> RATs, name, country), the slot and cycle
#   lengths, the rescue limits, the switches of the optional measurements,
#   PWRKEY / button pins, BLE, WDT. The Pico runs its OWN copy from the FS
#   (not frozen): the names and meanings are the contract with it.
# Does not: hold secrets (secrets.py) or the safety limits of a measurement
#   (they stay next to the code they guard: mode_*, c_points, mdm_*).
# Public: the constants; combos(), plmn_rats(), plmn_name(), plmn_country(),
#   mcc_of(), in_table(), apn_for().
# Called by: nearly every module (import config as cfg).

# ---------------- device and network ----------------
# None = take from secrets.py (the SAS token is issued for that exact ID).
DEVICE_ID = None

# APN is written by the firmware (AT+CGDCONT, only when different -- NVM).
APN_DEFAULT = "your.apn"
APN_BY_PLMN = {
    "23003": "your.apn",
}

PLMN_HOME = "23003"

# =========================================================================
#  NETWORK LIST -- the ONLY source
# =========================================================================
# RAT order inside one network. Mind the comma: ("nbiot",) is a tuple.
RAT_SEQUENCE = ("nbiot", "catm")

# Networks where the node may register. The country comes from the MCC of
# the serving network; only networks of that country are rotated. BOTH RATs
# are tried on every MNO -- the RAT tuple is only a HINT (order,
# rat_in_table in the data). The public copy keeps the two measured
# networks; add others according to your own SIM.
# PLMN -> (RATs, name, country, note)
PLMN_RAT = {
    "23001": (("nbiot",),           "T-Mobile CZ",  "Czech Republic",  ""),
    "23003": (("nbiot", "catm"),    "Vodafone CZ",  "Czech Republic",  ""),
}

# A (plmn, rat) that failed to register this many times IN A ROW is
# "rat_absent" (or "rejected") and skipped for RAT_ABSENT_RECHECK_S.
RAT_ABSENT_FAILS = 2
RAT_ABSENT_RECHECK_S = 7 * 24 * 3600

# =========================================================================
#  TIMING
# =========================================================================
# Time spent on one combo. Rules: SLOT_S >= duration(P) + 3 x INTERVAL_A_S,
# and the round length (SLOT_S x combos) must NOT divide 24 h -- otherwise
# every combo lands on the same hours each day (4 x 6300 s = 7 h).
SLOT_S = 6300
# First round: a combo WITHOUT a valid profile leaves its slot as soon
# as P (with C), B and one successful A are done, but not before this.
SLOT_FIRST_MIN_S = 30 * 60

# Mode A -- telemetry, the default activity (~7.8 kB per cycle).
INTERVAL_A_S = 600

# Mode B -- snapshot, per combo. Must be co-prime with the round length.
INTERVAL_B_S = 11 * 3600

# Mode G -- position, once a day (static node, a fix costs energy).
GNSS_PERIOD_S = 24 * 3600

# Mode P -- network profile.
PROFILE_TTL_S = 7 * 24 * 3600       # validity of a SUCCESSFUL profile
PROFILE_RETRY_S = 24 * 3600         # a failed one sooner, but not forever
# an INTERRUPTED mode C (plmn_drift, no registration at all,
# restore failed) runs again in the next slot of the combo; a retry at most
# once per this period (VF Cat-M would have waited for the 7 d TTL).
C_REDO_PERIOD_S = 24 * 3600

# =========================================================================
#  ROBUSTNESS
# =========================================================================
# Failures after which a combo is skipped until restart (registration only).
SLOT_FAIL_LIMIT = 3

# Rescue stage follows SILENCE and BOOT COUNT -- both survive a restart.
RESCUE_SILENT_1_S = 1 * 3600        # stage 1: AT+COPS=0
RESCUE_SILENT_2_S = 2 * 3600        # stage 2: + iotopmode=2 (both RATs)
RESCUE_SILENT_3_S = 4 * 3600        # stage 3: + back to plmn_good
RESCUE_SILENT_4_S = 6 * 3600        # stage 4: forget everything, restart
RESCUE_BOOTS_1 = 3
RESCUE_BOOTS_2 = 6
RESCUE_BOOTS_3 = 12
RESCUE_BOOTS_4 = 20

# Gap between rescue attempts; normal operation runs in between.
RESCUE_COOLDOWN_S = 1800

# Failed A cycles in a row before a restart (last resort).
RESET_AT_FAILS = 8

# --- silent modem: backoff instead of a restart every 60 s -------------
MODEM_AT_TRIES = 3                  # one AT must not decide "silent"
MODEM_SILENT_BACKOFF_S = (60, 120, 300, 600, 1800)
MODEM_SILENT_REPORT_S = 300         # from this backoff on, report ONCE

# RP2350 hardware watchdog (~8.3 s max, cannot be disabled). Fed from
# tick(); armed WDT_BOOT_GRACE_S after start or at the first successful
# cycle A, whichever comes first (after a restart P/C/rescue used to run
# unguarded). The grace is the Thonny window: Ctrl+C within 90 s of power.
# This file IS the deployment: True here (a "desk" False once got deployed).
WDT_ENABLED = True
WDT_TIMEOUT_MS = 8000
WDT_BOOT_GRACE_S = 90

# =========================================================================
#  PWRKEY (wire JP3.1 -> GP15, open drain)
# =========================================================================
# Released in boot.py, not in app (pad pull-down at reset, pitfall 73).
PWRKEY_PIN = 15            # None = not fitted
PWRKEY_ENABLED = True
PWRKEY_PULSE_MS = 550      # >=500 turns on, <650 keeps a running module on
PWRKEY_MAX_MS = 1500       # hard cap: >2 s low is a RESET

# Revive a deaf module WHERE deafness is detected (psm_disable, restore,
# rescue, cycle A): UART re-init -> 550 ms pulse -> RESET_N 2.5 s (the same
# pin, HW design 3.7).
REVIVE_ENABLED = True
RESET_PULSE_MS = 2500      # 2000-3800 ms = reset (HW design 3.7)
# a budget PER KIND, kept across restarts (store, RTC). A
# 550 ms pulse switches nothing off (below 650 ms, HW design 3.6.2.1): no
# gap, the hourly cap only detects a loop. RESET_N reboots the module: a
# gap and a smaller cap. Exhausted = no Pico restart (it would bypass the
# limit), the node waits for the budget with BLE running.
PWRKEY_MAX_PER_H = 6
RESET_MAX_PER_H = 3
RESET_MIN_GAP_S = 120

# Black box on flash: log lines while a dangerous operation is armed and
# inside revive(). Two files of this size (bb.txt + bb_old.txt).
BB_MAX_B = 4096

# Mode C range: "full" = TAU up to 40 d and Active 30 s, both behind the
# gates (proven PWRKEY wake-up); "stable" = gates closed: TAU max <= 12.9 d,
# no Active 30 s, everything else as before. One line to fall back.
MEASURE_LEVEL = "full"
# Active 30 s round of mode C. The first run on 23003/nbiot
# ended deaf -> revive level 2 -> psm_disable_failed, and the stop cost
# the eDRX phase. False = skip the round (TAU 27/40 d stays), until the
# desk test with raw AT logging explains it.
ACT30_ENABLED = True
# ACT_LOW: the LAST point of mode C asks T3324 = 2 s and lets the
# module SLEEP (no race with the close), PWRKEY wakes it -- the network's
# real minimum Active Time. Behind the Active-30 gate AND a proven PSM wake
# of mode B on this board (health.json psm_wake) AND the pulse budget;
# MEASURE_LEVEL "stable" closes it. A failed wake / CPSMS=0 / revive turns
# it off for the combo for ACT_LOW_SKIP_S.
ACT_LOW_ENABLED = True
ACT_LOW_SKIP_S = 7 * 24 * 3600

# =========================================================================
#  REAL PSM SLEEP IN MODE B
# =========================================================================
# Granted PSM in B: the module is NOT switched off but left to sleep;
# watched (UART read-only), woken by PWRKEY, the snapshot goes out as the
# MO message. False = B without sleep (CPSMS=0 + CFUN=0 right away).
B_SLEEP_ENABLED = True
PSM_OBSERVE_S = 120        # watch after the PSM entry
# Board identity for calib.json -- a FIXED string, never anything of the
# SIM or the module (IMSI, ICCID, IMEI).
BOARD_ID = "devkit-ws-bg95zero-1"
SENSOR_ID = "ina219_5v"    # INA219 on the 5 V input of the Waveshare board
# Hardware floor (module off, AT+QPOWD): at the first B, then
# weekly. A new value more than CALIB_DRIFT_MA from the stored one is NOT
# written until a second measurement agrees within CALIB_REPEAT_MA.
CALIB_PERIOD_S = 7 * 24 * 3600
CALIB_DRIFT_MA = 3.0
CALIB_REPEAT_MA = 1.0
# eDRX sleep needs QSCLK=1; without MAIN_DTR the only exit is RESET_N
# (pitfall 122) -> at most once per 24 h per combo with granted eDRX.
EDRX_SLEEP_TEST = False
EDRX_SLEEP_PERIOD_S = 24 * 3600

# =========================================================================
#  INTERFACES
# =========================================================================
BLE_ENABLED = True
BLE_NAME = "iot-hc"
BLE_WINDOW_S = 0           # 0 = advertise forever (mains powered, Phase 1)
BLE_LOG_LINES = 120
BLE_ADV_ON_BOOT = True

# Button: short = BLE window, long = mode P. None = not fitted.
# a button GP20 -> GND, 10 kOhm pull-up to 3V3 (the BTN_USER pin
# of board 2A; external pull-up: RP2350 erratum E9). Short = BLE advertising
# again, long >= 5 s = mode P (2 s was too easy to hit by mistake)
BUTTON_PIN = 20
BUTTON_LONG_MS = 5000

GNSS_ENABLED = True
# the place label of every message (BLE "site <name>" changes it,
# kept in health.json). a-z, 0-9, '-' only -- it is a tag in the cloud
SITE_DEFAULT = "domov"
# the bins of the B watch from a pool allocated at start
# (2 x 7280 B). False = allocated per watch (more free heap, the
# fragmentation risk back) -- only if the heap after the
# first A is below 200 kB (BLE "s": gc=)
BINS_POOL = True
# the RTT target (AT+QPING, once an hour per combo after the
# PUBACK of cycle A)
HEALTH_PING_HOST = "8.8.8.8"
# QuecLocator (AT+QLBS) -- fallback of mode G, needs a token.
QLBS_ENABLED = True
QLBS_TOKEN = None                   # None = token already stored in module
QLBS_TIMEOUT_S = 60

# ---------------- diagnostics of the failure paths ----------------
# Each switch takes its point out without going back in firmware; the code
# reads them with getattr(cfg, NAME, default): an older local config.py on
# the Pico runs with the defaults below.
DIAG_NONE_EXT = True        # B verdict none: sockets, MQTT, GNSS (diag2)
DIAG_FAIL = True            # a failed A: fail_this + fail_ctx (diagnose)
DIAG_FAIL_MAX_S = 20        # the whole diagnose(), its energy outside e_tx
DIAG_FAIL_FULL_S = 1800     # ping + DNS only this long after the last good
                            # publish (health.json last_ok_publish)
DL_SUB_MS = True            # dl.sub_ms: how long the QMTSUB took
LOG_RING_STATIC = True      # the BLE log ring in one preallocated buffer
RELOC_STRICT = True         # a move = MCC, or TAC changed on 2 combos
RELOC_CONFIRM_S = 8 * 3600  # ... within this long (one rotation round)
PHYS_LIMITS = True          # values outside a physical limit not sent
LABEL_COPS_ONLY = True      # the network label only from a numeric COPS?

# ---------------- the measurements of 12.2 (SPEC_fw12_2) ----------------
# Each changes the energy or the timing of the node; False in the local
# config.py gives that point back its 12.1 behaviour.
SLOT_CLOSE = True           # R4: slot_close (the last TX of a slot) queued
FIRST_A_FAST = True         # R5: the first A of a slot / after a mode at 60 s
PHASES = True               # R6: pwr.ph -- energy and time per phase of A
QENG_A = True               # R7: QENG servingcell in A, neighbour cells in B
RAI_TEST = True             # R1: RAI on UDP in P, once per combo / campaign
RAI_TARGET = None           # R1: (host, port); None = the DNS of the PDP, 9
DL_IDLE = True              # R3: one C2D after the RRC release; BLE "nat"
CAMPAIGN_S = 7 * 24 * 3600  # R1 / R2: once per combo within this
PSM_CYCLE = True            # R2: a whole PSM cycle, woken by T3412
PSM_CYCLE_MAX_S = 16200     # R2: 4.5 h per combo, then the fuse
PSM_CYCLE_DAY_S = 86400     # R2: 24 h per country and day
PSM_ORDER_WAIT_S = 86400    # R2: T waits <= this for a shorter T3412 first

# ---------------- the board ----------------
# "devkit" = Pico 2 WH + Waveshare BG95-M3 Zero (Phase 1); "2A" = the own
# board (board.py). A local config.py without BOARD runs the devkit.
# Board 2A in its local config.py: BOARD = "2A", BOARD_ID = "2a-r1-01",
# SENSOR_ID = "ina228_3v3", PWRKEY_PIN = None.
BOARD = "devkit"
OPS_BOARD = True            # ops.board (devkit / 2A) in the full ops block
MDM_BOOT_MAX_S = 30         # 2A: RDY after the modem branch on (estimate)
PSM_WAKE_2A = "powercycle"  # 2A: wake from PSM (12.1: powercycle only)


# ---------------- derived helpers ----------------
def plmn_rats(plmn):
    """RATs the list says a network offers (a hint). () = none listed or
    an unknown network."""
    e = PLMN_RAT.get(plmn)
    return e[0] if e else ()


def plmn_name(plmn):
    e = PLMN_RAT.get(plmn)
    return e[1] if e else "?"


def plmn_country(plmn):
    e = PLMN_RAT.get(plmn)
    return e[2] if e else "?"


def apn_for(plmn):
    """APN for a network; roaming on one SIM uses the home APN."""
    return APN_BY_PLMN.get(plmn, APN_DEFAULT)


def _rats(seq):
    """Clean RAT list: None = RAT_SEQUENCE, a string is wrapped, unknown
    technologies are dropped."""
    if seq is None:
        seq = RAT_SEQUENCE
    if isinstance(seq, str):
        seq = (seq,)
    return tuple([r for r in seq if r in ("nbiot", "catm")]) or ("nbiot",)


def mcc_of(plmn):
    """MCC (country) of a PLMN: its first 3 digits, or None."""
    p = str(plmn or "")
    return p[:3] if len(p) >= 5 and p.isdigit() else None


def in_table(plmn, rat):
    """Does the list say this MNO offers this RAT? (rat_in_table)"""
    return rat in plmn_rats(plmn)


def plmns_for_mcc(mcc):
    """Listed networks of one country: the home network first, then by
    PLMN (dict order is not guaranteed in MicroPython)."""
    out = sorted([p for p in PLMN_RAT if p[:3] == mcc])
    if PLMN_HOME in out:
        out.remove(PLMN_HOME)
        out.insert(0, PLMN_HOME)
    return out


def combos(mcc=None, rat_sequence_=None):
    """(plmn, rat) pairs rotated in the country `mcc` (None = the home
    country): EVERY listed MNO x EVERY RAT -- the list only orders
    them, RATs it names come first. A country not in the list -> []."""
    if mcc is None:
        mcc = mcc_of(PLMN_HOME)
    out = []
    seq = _rats(rat_sequence_)
    for plmn in plmns_for_mcc(mcc):
        hint = plmn_rats(plmn)
        for rat in [r for r in seq if r in hint] + \
                [r for r in seq if r not in hint]:
            out.append((plmn, rat))
    return out
