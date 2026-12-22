# report.py -- the skeleton and the labels of every message, the identity.
# Role: FW_VER, DEVICE_ID / USERNAME / TOPIC of the hub, the CA files;
#   base_msg() (type, ts, ops, the combo), label_msg() (plmn and rat READ
#   FROM THE MODULE right before writing, the intent only compared),
#   fail_msg() (mode_fail), revive_msgs(), sas_days().
# Does not: send (tx) or measure.
# Public: FW_VER, DEVICE_ID, USERNAME, TOPIC, CA_LOCAL, CA_UFS, base_msg,
#   label_msg, fail_msg, revive_msgs, sas_days.
# Called by: tx, inact, mode_*, c_points, c_run, rescue, rotation, startup,
#   ble_cmd, app.
import config as cfg
import store
import util
from secrets import DEVICE_ID as SEC_DEVICE_ID, HUB, SAS_TOKEN
from util import log, now_epoch, now_iso


FW_VER = "12.2"
DEVICE_ID = cfg.DEVICE_ID or SEC_DEVICE_ID
USERNAME = HUB + "/" + DEVICE_ID + "/?api-version=2021-04-12"
TOPIC = "devices/" + DEVICE_ID + "/messages/events/"

CA_LOCAL = "digicert_g2.pem"
CA_UFS = "digicert_g2.pem"


# =========================================================================
#  LABELS: what is really measured
# =========================================================================
def label_msg(modem, slot, msg, net=None):
    """Read the real network from the module and label the message.
    Returns the net dict. LABEL ONLY WITH A CONFIRMED REGISTRATION
    (pitfall 76): otherwise "unknown" and the cell goes to camped_plmn.
    Read AT THE MOMENT of measuring, not at the end of the mode."""
    if net is None:
        net = modem.net_info()
    plmn = net.get("oper") or "unknown"
    if net.get("label_why"):
        plmn = None                      # registered, COPS? not numeric
        msg["ops"]["label_why"] = net["label_why"]
    rat = net.get("rat") or slot["rat"]
    msg["plmn"] = plmn
    msg["rat"] = rat
    msg["registered"] = bool(net.get("registered"))     # bool -> tag
    if net.get("camped_plmn"):
        msg["camped_plmn"] = net["camped_plmn"]
        if net.get("camped_earfcn") is not None:
            msg["camped_earfcn"] = net["camped_earfcn"]
        log("!! label NOT filled: camped on %s (EARFCN %s), registration "
            "not confirmed" % (net["camped_plmn"], net.get("camped_earfcn")))
    if slot.get("plmn") and plmn != slot["plmn"]:
        msg["plmn_expected"] = slot["plmn"]
        if plmn in (None, "unknown"):
            log("!! registration not confirmed -- slot is %s, label unknown"
                % slot["plmn"])
        else:
            log("!! FINDING: measuring on %s, but the slot is %s"
                % (plmn, slot["plmn"]))
    if slot.get("rat") and rat != slot["rat"]:
        msg["rat_expected"] = slot["rat"]
    if plmn not in (None, "unknown"):
        msg["rat_in_table"] = rat in cfg.plmn_rats(plmn)
    return net


def base_msg(slot, typ):
    """Skeleton of every message; ops.fw is mandatory (tag fw).
    ops.site (tag site) -- where it was measured."""
    return {"type": typ, "ts": now_iso(),
            "ops": {"fw": FW_VER, "site": store.site()},
            "slot": slot.get("idx", 0)}


def sas_days(token=None, now=None):
    """Days until the SAS token expires (its se=<epoch>), or None
    (no se, clock not set). The token itself never goes anywhere."""
    tok = SAS_TOKEN if token is None else token
    now = now_epoch() if now is None else now
    if not util.epoch_valid(now):
        return None
    for part in (tok or "").replace(" ", "&").split("&"):
        if part.startswith("se="):
            try:
                return int((int(part[3:]) - now) // 86400)
            except ValueError:
                return None
    return None


def fail_msg(mode, slot, why, extra=None):
    """A mode crashed or did not finish. ALWAYS sent -- otherwise a crashed
    mode looks like a mode that was never planned."""
    m = base_msg(slot, "mode_fail")
    m["mode"] = mode
    m["why"] = str(why)[:120]
    m["plmn"] = slot.get("plmn") or "unknown"
    m["rat"] = slot.get("rat") or "unknown"
    if extra:
        m.update(extra)
    if isinstance(why, MemoryError):
        # the sum AND the largest block at the failure
        m["mem_free"] = util.mem_free()
        m["mem_max_blk"] = util.mem_max_blk()
    if m["why"] in BB_WHYS:
        m["bb_tail"] = store.bb_tail(700)   # what the module did before
    return m


BB_WHYS = ("psm_disable_failed", "edrx_disable_failed", "no_reg",
           "restore_failed")


REVIVE_KEYS = ("why", "ok", "level", "saw_rdy", "cops_kind",
               "cpsms_mode_after", "t_answer_s", "t_revive_s", "i_before_ma",
               "i_max_before_ma", "quiet_before", "pulse_ms", "pulse_valid",
               "reset_ms", "reset_valid", "esc_ok", "stop", "was", "was_by")


def revive_msgs(ctx, slot):
    """Turn unreported modem.revive_log entries into "revive" messages and
    persist the evidence: store.revive_mark(); a level-2 answer after a
    VALID pulse is the proof behind pwrkey_wake (the gates)."""
    modem = ctx["modem"]
    log_ = getattr(modem, "revive_log", None)
    if not log_:
        return []
    out = []
    while log_:
        rv = log_.pop(0)
        m = base_msg(slot or {}, "revive")
        m["plmn"] = (slot or {}).get("plmn") or "unknown"
        m["rat"] = (slot or {}).get("rat") or "unknown"
        for k in REVIVE_KEYS:
            if rv.get(k) is not None:
                m[k] = rv[k]
        m["bb_tail"] = store.bb_tail(700)    # revive lines are in it
        store.revive_mark(rv.get("level"))
        ctx["revives"] = ctx.get("revives", 0) + 1
        if rv.get("ok") and rv.get("level") == 2 and rv.get("pulse_valid"):
            store.pwrkey_wake_mark()
        out.append(m)
    return out
