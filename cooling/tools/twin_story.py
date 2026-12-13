"""
What a plain thermostat cannot show, computed on the PC from the rows the N3 twin sends (no board change):
  1) NO-FAN WORLD : when the fan starts, the twin state of that moment (T_w, T_c, R_ca) is frozen and the same
                    2-node model keeps running with the fan off -> "how hot would the motor be without the fan"
  2) PAST FORECAST: every 10-min forecast is kept and drawn at the time it was made for, so it can be compared with
                    what really happened. Forecasts assume constant fan and heater: if one of them changed inside
                    the 10 minutes, that forecast is dropped (not counted as hit or miss).
  3) ETA          : minutes until the case reaches the fan-on temperature.
The no-fan curve is a model estimate, it is never measured.
"""
import math
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "model"))
import twin_ref as tr  # noqa: E402

HORIZON_MIN = tr.HORIZON_S / 60
FAN_ON_C = 35.0                 # fan_proto.h FAN_ON_C
RCA_WINDOW = 60                 # R_ca of the no-fan world = median of the last 60 fan-off samples
REJOIN_K = 0.5                  # no-fan world ends when the real case (fan off) is this close again
NAN = float("nan")
_model = tr.Twin()


def advance(tw, tc, g, p, ta, seconds):
    """fan-off model, 1 s steps"""
    for _ in range(max(1, round(seconds))):
        d1, d2 = tr.deriv(tw, tc, g * _model.phi(0, tc - ta), p, ta)
        tw, tc = tw + d1, tc + d2
    return tw, tc


class NoFan:
    """feed(t_min, tw, tc, rca, p, ta, fan) once per row; .t / .y hold the curve (nan = no fan-free world running)"""

    def __init__(self):
        self.t, self.y = [], []
        self.s = None           # (tw, tc, g) of the fan-free world
        self.rca, self.prev, self.ta = [], None, NAN

    def feed(self, t, tw, tc, rca, p, ta, fan):
        if ta == ta:
            self.ta = ta
        ok = all(v == v for v in (tw, tc, rca, p, self.ta))
        if fan == 0 and self.s is None and rca == rca:
            self.rca = (self.rca + [rca])[-RCA_WINDOW:]
        if ok and fan > 0 and self.s is None and self.prev and self.rca:
            self.s = (self.prev[1], self.prev[2], 1 / statistics.median(self.rca))
        if self.s and ok:
            dt = min(max((t - self.prev[0]) * 60, 1), 30)
            self.s = (*advance(*self.s, p, self.ta, dt), self.s[2])
            if fan == 0 and self.s[1] - tc < REJOIN_K:
                self.s, self.rca = None, []
        self.t.append(t)
        self.y.append(self.s[1] if self.s else NAN)
        if ok:
            self.prev = (t, tw, tc)


def forecasts(t, tc_est, pred, key):
    """t [min], pred[i] = forecast made at t[i] for t[i]+10 min, key[i] = (fan, heater).
    -> (x, y) of all forecasts that are still valid, list of (error, forecast) of those whose time has come."""
    n, end = len(t), [0] * len(t)
    for i in range(n - 1, -1, -1):
        end[i] = end[i + 1] if i + 1 < n and key[i + 1] == key[i] else i     # last row with the same conditions
    x, y, done, j = [], [], [], 0
    for i in range(n):
        due = t[i] + HORIZON_MIN
        ok = pred[i] == pred[i] and t[end[i]] >= min(due, t[-1]) - 1e-9
        x.append(due)
        y.append(pred[i] if ok else NAN)
        if ok and due <= t[-1]:
            while t[j] < due:
                j += 1
            if tc_est[j] == tc_est[j]:
                done.append((pred[i] - tc_est[j], pred[i], i))
    return x, y, done


def eta_min(tw, tc, rca, p, ta, limit=FAN_ON_C, max_min=60):
    """minutes until the case reaches `limit` with the fan off; None = not within max_min"""
    if not all(math.isfinite(v) for v in (tw, tc, rca, p, ta)) or rca <= 0:
        return None
    for k in range(0, max_min * 6):
        if tc >= limit:
            return k / 6
        tw, tc = advance(tw, tc, 1 / rca, p, ta, 10)
    return None
