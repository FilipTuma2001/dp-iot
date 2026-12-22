# boot.py -- runs BEFORE main.py (the app) at every reset; on the FS.
# Role: RELEASE PWRKEY before the RP2350 pad pull-down holds it low. After
#   reset the pads have an internal pull-down (~50-80 kOhm) that drags
#   PWRKEY (1.5 V through a weak pull-up) below VILmax = 0.45 V. RESET_N is
#   the same net inside the module, so > 2 s low is a RESET loop (pitfall
#   73). Here, not in app: ~200 ms after boot instead of > 1 s of imports.
#   pull=None is mandatory: OPEN_DRAIN alone does NOT disable the pull-down.
# Does not: anything on board 2A (config.BOARD = "2A"): no PWRKEY there,
#   the hardware holds the safe state (R26 keeps MDM_PWR_EN low) and GP15
#   (MDM_P1_DRV) must stay low -- board.start() sets the outputs.
# Public: nothing. Called by: MicroPython at reset.

try:
    from machine import Pin
    import config as cfg
    _pin = getattr(cfg, "PWRKEY_PIN", None)
    if getattr(cfg, "BOARD", "devkit") == "2A":
        _pin = None
    if _pin is not None:
        Pin(_pin, Pin.OPEN_DRAIN, value=1, pull=None)
except Exception as e:
    print("boot.py: PWRKEY not released:", e)
