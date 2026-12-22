# bg95.py -- the modem BG95-M3 = the chain of its layers.
# Role: class BG95(Gnss) -- At -> Power -> Reg -> Sel -> Data -> Psm ->
#   Probe -> Gnss, one class each, single inheritance (no MRO questions
#   under MicroPython); callers keep writing modem.wait_reg().
# Does not: anything else.
# Public: BG95(log, tick, sample).
# Called by: app (modem_up).
from mdm_gnss import Gnss


class BG95(Gnss):
    pass
