# meter.py -- the running energy integral of the node.
# Role: EnergyMeter over an INA219: every sample() adds V x I x dt, keeps
#   the mean / max current and the lowest bus voltage of the window;
#   stats() gives the window's block pwr (i_avg_ma, e_mj, win_s, ...).
#   A meter with an energy register (INA228, board 2A) gives e_mj from it
#   (energy_delta_mj); the 10 Hz samples stay for the mean, i_max, v_min.
#   12.2 R6: mark(name) books (e_mj, ticks) at a phase boundary of cycle
#   A, only while armed (marks is a dict; every reset() disarms).
# Does not: keep samples (running sums only), decide the window (callers).
# Public: EnergyMeter(ina): reset(), sample(), stats(), mark(), e_mj,
#   marks, exact.
# Called by: app (one meter, sampled by tick() and the main loop).
import time


class EnergyMeter:
    """Running energy integral (V*I*dt) with running sums -- no buffers."""

    def __init__(self, ina):
        self.ina = ina
        self._de = getattr(ina, "energy_delta_mj", None)
        self.exact = self._de is not None   # energy register: no 10 Hz limit
        self.reset()

    def reset(self):
        self.e_mj = 0.0
        self.i_sum = 0.0
        self.i_max = 0.0
        self.n = 0
        self.v_min = None            # the lowest vbus (brown-out)
        self._last = time.ticks_ms()
        self._t0 = self._last        # window start (independent of _last)
        self.marks = None            # R6: armed by cycle A (a dict)
        if self._de is not None:
            self._de()               # the register read that starts it

    def sample(self):
        i_a = self.ina.current()
        now = time.ticks_ms()
        v = self.ina.vbus()
        if self.v_min is None or v < self.v_min:
            self.v_min = v
        if self._de is None:
            self.e_mj += v * i_a * time.ticks_diff(now, self._last)
        else:
            self.e_mj += self._de()
        self._last = now
        self.i_sum += i_a
        self.n += 1
        if i_a > self.i_max:
            self.i_max = i_a
        return i_a

    def mark(self, name):
        """R6: a phase boundary -- a fresh sample, then (e_mj, ticks) under
        name. Nothing while disarmed (outside cycle A)."""
        if self.marks is None:
            return
        try:
            self.sample()
        except Exception:
            pass
        self.marks[name] = (self.e_mj, time.ticks_ms())

    def stats(self):
        """win_s = window length e_mj belongs to; mean power e_mj/win_s
        [mW] does not depend on the cycle length."""
        avg = (self.i_sum / self.n * 1000) if self.n else 0.0
        win = time.ticks_diff(time.ticks_ms(), self._t0) / 1000
        out = {"i_avg_ma": round(avg, 2),
               "i_max_ma": round(self.i_max * 1000, 2),
               "e_mj": round(self.e_mj, 1),
               "win_s": round(win, 1),
               "vbus_v": round(self.ina.vbus(), 3)}
        if self.v_min is not None:
            out["v_min"] = round(self.v_min, 3)
        return out
