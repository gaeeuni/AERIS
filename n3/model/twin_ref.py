"""
Python mirror of firmware twin.c (2-node RC with dT-dependent natural convection + 3-state EKF),
used to
  1) check the estimator against the Icepak heat-up curves before flashing (--validate), and
  2) replay logged CSVs on the PC (later: the 3D viewer back end).

Model (identical to twin.c):
  C_w dTw/dt = P - (Tw - Tc)/R_wc
  C_c dTc/dt = (Tw - Tc)/R_wc - G*k_fan[m]*phi_m(dT)*(Tc - Ta),   dT = Tc - Ta
  phi_m(dT)  = (max(dT, DT_MIN)/DT_REF)^PHI_N[m]
  G = 1/R_ca = fan-off conductance AT dT = DT_REF (operating-point independent health indicator)

Run:  python twin_ref.py --validate             # Icepak natural 3.92 W, fan 2 m/s, 2 W / 6 W steady states
      python twin_ref.py                        # old demo: 2.7 W curve (linearly SCALED, not ground truth for n)
      python twin_ref.py ../data/heat_x.csv --p 2.7   # replay a logger CSV
Keep the constants identical to twin.c / app.c. (Python uses float64, the MCU float32.)
"""
import argparse
import csv
import math
from pathlib import Path

import numpy as np

# ---- parameters (app.c TWIN_PARAMS) ----
R_WC, C_W, C_C, R_CA0 = 1.376, 23.4, 100.6, 8.63   # refit with n = 0.16 (old n = 0 set: 30 / 90 / 8.83)
FAN_GAIN = [1.0, 1.801, 2.067]         # Icepak fan sweep: 1 m/s and 2 m/s (see app.c); 2 m/s R = 8.63/2.067 = 4.175 K/W (sweep 4.392, -4.9 %)
PHI_N = [0.16, 0.0, 0.0]               # dT exponent: natural convection only (Icepak v=0 2 W vs 6 W)
DT_REF, DT_MIN = 35.0, 2.0             # r_ca0 / fan_gain defined at 3.92 W (dT ~ 35 K); phi frozen below 2 K
# ---- tuning (twin.c / twin.h) ----
Q_TW, Q_TC, Q_G, R_MEAS = 1e-3, 1e-4, 2e-7, 0.0225
P0 = [1.0, 0.25, 9e-4]
GATE_SIGMA, GATE_MIN_K, RESYNC_N = 4.0, 1.5, 10
G_MIN, G_MAX = 0.02, 1.0
PRED_DT, HORIZON_S, PHI_EVERY = 5.0, 600.0, 6
PRED_N = int(HORIZON_S / PRED_DT)
TC_WARN, TC_CRIT, TW_CRIT = 50.0, 65.0, 90.0
TC_TARGET, TC_HYST = 35.0, 2.0
OK, WARN, CRIT = 0, 1, 2

RESULTS = Path(__file__).resolve().parent.parent / "ansys" / "results"


def deriv(tw, tc, g_eff, p, ta):
    q = (tw - tc) / R_WC
    return (p - q) / C_W, (q - g_eff * (tc - ta)) / C_C


class Twin:
    def __init__(self, r_ca0=None, phi_n=None, dt_ref=DT_REF, dt_min=DT_MIN):
        self.r_ca0 = R_CA0 if r_ca0 is None else r_ca0
        self.phi_n = list(PHI_N if phi_n is None else phi_n)
        self.dt_ref, self.dt_min = dt_ref, dt_min
        self.phi_lo = [1.0 if n == 0 else (dt_min / dt_ref) ** n for n in self.phi_n]
        self.x = None
        self.P = None
        self.rej = 0

    def phi(self, m, d):
        n = self.phi_n[m]
        if n == 0:
            return 1.0
        if not d > self.dt_min:
            return self.phi_lo[m]
        return (d / self.dt_ref) ** n

    def start(self, z):
        self.x = np.array([z, z, 1.0 / self.r_ca0])
        self.P = np.diag(P0)
        self.rej = 0

    def tc_ss(self, m, g, p, ta):
        gk = g * FAN_GAIN[m]
        n = self.phi_n[m]
        if n == 0 or p <= gk * self.phi_lo[m] * self.dt_min:
            return ta + p / (gk * self.phi_lo[m])
        return ta + self.dt_ref * (p / (gk * self.dt_ref)) ** (1.0 / (1.0 + n))

    def step(self, dt, p, ta, z, fan=0):
        if self.x is None:
            if z != z:
                return None
            self.start(z)
            self.rec_prev = 0
        if ta != ta:
            ta = self.x[1]
        m = fan
        k = FAN_GAIN[m]
        tw, tc, g = self.x
        d = tc - ta
        ph = self.phi(m, d)
        s = 1.0 + self.phi_n[m] if (self.phi_n[m] != 0 and d > self.dt_min) else 1.0
        a, b = 1 / (R_WC * C_W), 1 / (R_WC * C_C)
        F = np.array([[1 - dt * a, dt * a, 0],
                      [dt * b, 1 - dt * (b + g * k * ph * s / C_C), -dt * k * ph * d / C_C],
                      [0, 0, 1]])
        dtw, dtc = deriv(tw, tc, g * k * ph, p, ta)
        self.x = np.array([tw + dt * dtw, tc + dt * dtc, g])
        self.P = F @ self.P @ F.T + np.diag([Q_TW * dt, Q_TC * dt, Q_G * dt])
        if getattr(self, "hold", False):                 # twin_hold_rca(): no correlation -> G is not corrected
            self.P[:2, 2] = self.P[2, :2] = 0.0
        rejected = False
        if z == z:
            y = z - self.x[1]
            S = self.P[1, 1] + R_MEAS
            if abs(y) > GATE_SIGMA * math.sqrt(S) and abs(y) > GATE_MIN_K:
                self.rej += 1
                rejected = self.rej < RESYNC_N
                if not rejected:
                    g = self.x[2]
                    self.start(z)
                    self.x[2] = g
            else:
                self.rej = 0
                K = self.P[:, 1] / S
                self.x = self.x + K * y
                self.P = self.P - np.outer(K, self.P[1, :])
                self.P = 0.5 * (self.P + self.P.T)
                self.x[2] = min(max(self.x[2], G_MIN), G_MAX)
        g = self.x[2]
        phi_now = self.phi(m, self.x[1] - ta)
        out = {"t_w": self.x[0], "t_c": self.x[1], "r_ca": 1 / g,
               "r_ca_sigma": math.sqrt(max(self.P[2, 2], 0)) / g ** 2, "rejected": rejected,
               "r_ca_now": 1 / (g * k * phi_now), "tc_pred": [], "tw_pred": [], "tc_ss": []}
        fan_rec = None
        for mm in range(len(FAN_GAIN)):
            gk = g * FAN_GAIN[mm]
            tw_, tc_ = self.x[0], self.x[1]
            ph_ = phi_now if mm == m else self.phi(mm, tc_ - ta)
            for i in range(PRED_N):
                if i > 0 and i % PHI_EVERY == 0:
                    ph_ = self.phi(mm, tc_ - ta)
                d1, d2 = deriv(tw_, tc_, gk * ph_, p, ta)
                tw_ += PRED_DT * d1
                tc_ += PRED_DT * d2
            out["tc_pred"].append(tc_)
            out["tw_pred"].append(tw_)
            out["tc_ss"].append(self.tc_ss(mm, g, p, ta))
            lim = TC_TARGET - (TC_HYST if mm < self.rec_prev else 0.0)
            if fan_rec is None and out["tc_ss"][-1] < lim:
                fan_rec = mm
        out["fan_rec"] = len(FAN_GAIN) - 1 if fan_rec is None else fan_rec
        self.rec_prev = out["fan_rec"]
        h = OK
        if out["tc_ss"][m] >= TC_WARN or out["r_ca"] > 1.4 * self.r_ca0:
            h = WARN
        if self.x[1] >= TC_CRIT or self.x[0] >= TW_CRIT or out["tw_pred"][m] >= TW_CRIT:
            h = CRIT
        out["health"] = h
        return out


# ---------------------------------------------------------------- validation helpers
def load_icepak(name):
    rows = list(csv.DictReader(open(RESULTS / name, encoding="utf-8")))
    col = lambda k: np.array([float(r[k]) for r in rows])
    return col("time_s"), col("T_case"), col("T_winding"), col("T_ambient")


def open_loop(t, p, ta, fan, phi_n, r_ca=None, dt=1.0):
    """Plain model simulation (no measurement), same equations as the EKF prediction."""
    r_ca = R_CA0 if r_ca is None else r_ca
    tw_ = Twin(r_ca0=r_ca, phi_n=phi_n)
    g = 1.0 / r_ca
    tw = tc = ta[0]
    TW, TC = [tw], [tc]
    for i in range(1, t.size):
        ph = tw_.phi(fan, tc - ta[i - 1])
        d1, d2 = deriv(tw, tc, g * FAN_GAIN[fan] * ph, p, ta[i - 1])
        tw += dt * d1
        tc += dt * d2
        TW.append(tw)
        TC.append(tc)
    return np.array(TW), np.array(TC)


def noisy(tc_true, seed=1, n_spikes=15):
    rng = np.random.default_rng(seed)
    z = tc_true + rng.normal(0, 0.15, tc_true.size)
    idx = rng.choice(tc_true.size, n_spikes, replace=False)
    z[idx] += rng.choice([-1, 1], n_spikes) * rng.uniform(5, 60, n_spikes)
    return z


def rmse(a, b):
    return float(np.sqrt(np.mean((np.asarray(a) - np.asarray(b)) ** 2)))


def ekf_run(t, z, p, ta, fan, phi_n, r_ca_init):
    tw_ = Twin(r_ca0=r_ca_init, phi_n=phi_n)
    out = [tw_.step(1.0, p, ta[i], z[i], fan) for i in range(t.size)]
    return out


def set_params(c_w, c_c, r_ca0):
    """Swap the model constants (validation only; the firmware has one fixed set)."""
    global C_W, C_C, R_CA0
    C_W, C_C, R_CA0 = c_w, c_c, r_ca0


def fit_natural(n, t, tc_true, tw_true, ta, p):
    """Least-squares fit of (R_ca at DT_REF, C_w, C_c) to an Icepak heat-up for a fixed exponent n."""
    from scipy.optimize import least_squares
    saved = (C_W, C_C, R_CA0)

    def res(q):
        set_params(q[1], q[2], q[0])
        TW, TC = open_loop(t, p, ta, 0, [n, 0, 0])
        return np.r_[TC - tc_true, TW - tw_true][::10]
    q = least_squares(res, [8.8, 30.0, 90.0], x_scale=[1, 10, 10]).x
    set_params(*saved)
    return float(q[0]), float(q[1]), float(q[2])


def validate():
    P_NAT = 3.92
    FW = (C_W, C_C, R_CA0)                 # firmware set (n = 0.16, refit below)
    OLD = (30.0, 90.0, 8.83)               # previous set (single-exponential fit, n = 0)
    sel = lambda o, k: np.array([x[k] for x in o])
    print("=" * 100)
    # ---- (a) natural convection 3.92 W heat-up (Icepak, 3600 s) ----
    ti, tci, twi, tai = load_icepak("heatup_Motor_v2_HeatUp.csv")
    t = np.arange(0, ti[-1] + 1, 1.0)
    tc_true, tw_true, ta = (np.interp(t, ti, v) for v in (tci, twi, tai))
    print(f"(a) natural convection, {P_NAT} W, Icepak heat-up {t[-1]:.0f} s "
          f"(final Tc {tc_true[-1]:.2f}, Tw {tw_true[-1]:.2f}, Ta {ta[-1]:.2f})")
    fit0 = fit_natural(0.0, t, tc_true, tw_true, ta, P_NAT)
    fit16 = fit_natural(0.16, t, tc_true, tw_true, ta, P_NAT)
    print(f"  refit (R_ca@35K, C_w, C_c): n=0.16 -> {fit16[0]:.3f} K/W, {fit16[1]:.2f}, {fit16[2]:.2f} J/K;"
          f"  n=0 -> {fit0[0]:.3f}, {fit0[1]:.2f}, {fit0[2]:.2f}")
    print(f"  firmware set: n=0.16, R_ca0 {FW[2]}, C_w {FW[0]}, C_c {FW[1]}")
    cases = [("n=0.16 firmware", 0.16, FW), ("n=0    old 30/90/8.83", 0.0, OLD),
             ("n=0    refit", 0.0, (fit0[1], fit0[2], fit0[0])), ("n=0.16 old 30/90/8.83", 0.16, OLD)]
    for name, n0, prm_ in cases:
        set_params(*prm_)
        TW, TC = open_loop(t, P_NAT, ta, 0, [n0, 0, 0])
        print(f"  open loop {name:22s}: Tc RMSE {rmse(TC, tc_true):.3f} K (end {TC[-1] - tc_true[-1]:+.2f}), "
              f"Tw RMSE {rmse(TW, tw_true):.3f} K (end {TW[-1] - tw_true[-1]:+.2f})")
    z = noisy(tc_true)
    for name, n0, prm_ in cases[:3]:
        set_params(*prm_)
        o = ekf_run(t, z, P_NAT, ta, 0, [n0, 0, 0], 12.0)
        tc_e, tw_e, rca = sel(o, "t_c"), sel(o, "t_w"), sel(o, "r_ca")
        oc = ekf_run(t, z, P_NAT, ta, 0, [n0, 0, 0], R_CA0)
        rc = sel(oc, "r_ca")
        w10, w20 = t >= 600, t >= 1200
        marks = " ".join(f"{m}m {rca[min(m * 60, t.size - 1)]:.2f}" for m in (5, 10, 20, 30, 45, 60))
        print(f"  EKF {name} (R_ca init 12): Tc RMSE {rmse(tc_e[60:], tc_true[60:]):.3f} K, "
              f"Tw RMSE {rmse(tw_e[60:], tw_true[60:]):.3f} K, Tw end {tw_e[-1] - tw_true[-1]:+.2f} K, "
              f"rejected {int(sum(x['rejected'] for x in o))}/15")
        print(f"      R_ca {marks} | final {rca[-1]:.3f} +- {o[-1]['r_ca_sigma']:.3f} (now {o[-1]['r_ca_now']:.3f}),"
              f" Tss_off {o[-1]['tc_ss'][0]:.2f}")
        print(f"      drift: init 12, 20..60 min range {np.ptp(rca[w20]):.3f} K/W "
              f"({100 * np.ptp(rca[w20]) / rca[-1]:.1f} %); init R_ca0, 10..60 min range "
              f"{np.ptp(rc[w10]):.3f} K/W ({100 * np.ptp(rc[w10]) / rc[-1]:.1f} %), "
              f"5 min {rc[300]:.3f} -> 60 min {rc[-1]:.3f}")
        ew = sel(oc, "t_w") - tw_true          # virtual-sensor transient (init R_ca0)
        print("      Tw err (init R_ca0) " + " ".join(f"{m}m {ew[m * 60]:+.2f}" for m in (1, 2, 5, 10))
              + f" | Tw RMSE 20..60 min {rmse(ew[w20], 0):.3f} K")
    set_params(*FW)

    # ---- (b) fan 2 m/s heat-up (mode 2, gain 2.067), 1800 s ----
    print("-" * 100)
    ti, tci, twi, tai = load_icepak("heatup_Motor_v2_FanHeatUp.csv")
    t = np.arange(0, ti[-1] + 1, 1.0)
    tc_true, tw_true, ta = (np.interp(t, ti, v) for v in (tci, twi, tai))
    print(f"(b) fan 2 m/s, {P_NAT} W, Icepak heat-up {t[-1]:.0f} s (final Tc {tc_true[-1]:.2f}, "
          f"Tw {tw_true[-1]:.2f}); fan mode 2 (k {FAN_GAIN[2]}, n 0)")
    z = noisy(tc_true, seed=2)
    for name, prm_ in (("firmware", FW), ("old 30/90/8.83", OLD)):
        set_params(*prm_)
        TW, TC = open_loop(t, P_NAT, ta, 2, PHI_N)
        print(f"  open loop {name:15s} (R_ca0/k {R_CA0 / FAN_GAIN[2]:.3f} K/W): Tc RMSE {rmse(TC, tc_true):.3f} K "
              f"(end {TC[-1] - tc_true[-1]:+.2f}), Tw RMSE {rmse(TW, tw_true):.3f} K (end {TW[-1] - tw_true[-1]:+.2f})")
        for r0 in (12.0, R_CA0):
            o = ekf_run(t, z, P_NAT, ta, 2, PHI_N, r0)
            tc_e, tw_e, rca = sel(o, "t_c"), sel(o, "t_w"), sel(o, "r_ca")
            print(f"    EKF (R_ca init {r0:5.2f}): Tc RMSE {rmse(tc_e[60:], tc_true[60:]):.3f} K, "
                  f"Tw RMSE {rmse(tw_e[60:], tw_true[60:]):.3f} K, Tw end {tw_e[-1] - tw_true[-1]:+.2f} K, "
                  f"final R_ca {rca[-1]:.3f} (now {o[-1]['r_ca_now']:.3f}), "
                  f"rejected {int(sum(x['rejected'] for x in o))}/15")
    set_params(*FW)

    # ---- (c) steady states 2 W / 6 W at v=0 ----
    print("-" * 100)
    ic = {}
    for r in csv.DictReader(open(RESULTS / "sweep_ext_power.csv", encoding="utf-8")):
        if float(r["v_mps"]) == 0.0:
            ic[float(r["P_W"])] = float(r["T_case"]) - float(r["T_ambient"])
    print("(c) open-loop steady state, natural convection (Icepak v=0, design Motor_v2_FanPower):")
    print(f"      Icepak: dT 2 W {ic[2.0]:.2f} K (R {ic[2.0] / 2:.3f}), 6 W {ic[6.0]:.2f} K (R {ic[6.0] / 6:.3f}), "
          f"ratio dT6/dT2 {ic[6.0] / ic[2.0]:.3f}, R6/R2 {ic[6.0] / 6 / (ic[2.0] / 2):.3f}")
    for name, n0, r_ca in (("n=0.16 firmware", 0.16, FW[2]), ("n=0    old 8.83", 0.0, OLD[2])):
        tw_ = Twin(r_ca0=r_ca, phi_n=[n0, 0, 0])
        d = {p: tw_.tc_ss(0, 1 / r_ca, p, 0.0) for p in (2.0, 3.92, 6.0)}
        print(f"      {name}: dT 2 W {d[2.0]:.2f} K ({100 * (d[2.0] / ic[2.0] - 1):+.1f} %), "
              f"3.92 W {d[3.92]:.2f} K, 6 W {d[6.0]:.2f} K ({100 * (d[6.0] / ic[6.0] - 1):+.1f} %), "
              f"ratio dT6/dT2 {d[6.0] / d[2.0]:.3f}, R6/R2 {d[6.0] / 6 / (d[2.0] / 2):.3f}")
    for n0 in (0.16, 0.0):
        rr = {p: ic[p] / p * (max(ic[p], DT_MIN) / DT_REF) ** n0 for p in (2.0, 6.0)}
        print(f"      R_ca the EKF converges to (fan-off, @{DT_REF:.0f} K) with n={n0:4.2f}: 2 W {rr[2.0]:.3f}, "
              f"6 W {rr[6.0]:.3f} K/W -> change {100 * (rr[6.0] / rr[2.0] - 1):+.1f} % (stationarity across power)")
    print("  note: the v=0 points come from the fan design (inlet face = wall), so only the ratio is a clean")
    print("        test of n; heatup_Motor_v2_HeatUp_scaled_2p7W.csv is a LINEAR scaling of the 3.92 W run")
    print("        and therefore is not ground truth for the dT dependence.")


def demo_icepak():
    """Old demo on the 2.7 W curve. NOTE: that curve is the 3.92 W run scaled linearly (n = 0 by
    construction), so with n = 0.16 the R_ca estimate is not expected to be exactly stationary here."""
    src = RESULTS / "heatup_Motor_v2_HeatUp_scaled_2p7W.csv"
    rows = list(csv.DictReader(open(src, encoding="utf-8")))
    t_i = np.array([float(r["time_s"]) for r in rows])
    tc_i = np.array([float(r["T_case"]) for r in rows])
    tw_i = np.array([float(r["T_winding"]) for r in rows])
    ta = float(rows[0]["T_ambient"])
    t = np.arange(0, t_i[-1] + 1, 1.0)
    tc_true = np.interp(t, t_i, tc_i)
    tw_true = np.interp(t, t_i, tw_i)
    z = noisy(tc_true)

    tw_ = Twin(r_ca0=12.0)          # deliberately wrong start (true about 8.8 K/W)
    out = [tw_.step(1.0, 2.7, ta, zz) for zz in z]
    for m in (0, 5, 10, 20, 30, 45, 60):
        i = min(int(m * 60), t.size - 1)
        o = out[i]
        print(f"{m:3d} min  Tc meas {z[i]:6.2f} est {o['t_c']:6.2f} (true {tc_true[i]:6.2f})  "
              f"Tw est {o['t_w']:6.2f} (Icepak {tw_true[i]:6.2f})  R_ca {o['r_ca']:5.2f}±{o['r_ca_sigma']:.2f} "
              f"(now {o['r_ca_now']:5.2f})  Tss off/50/100 {o['tc_ss'][0]:.1f}/{o['tc_ss'][1]:.1f}/{o['tc_ss'][2]:.1f}")
    rej = sum(o["rejected"] for o in out)
    err = np.array([o["t_c"] for o in out]) - tc_true
    print(f"spikes injected 15, rejected {rej};  Tc est RMSE {np.sqrt(np.mean(err[60:] ** 2)):.3f} K")
    print("(scaled 2.7 W curve = linear scaling of the 3.92 W run: not ground truth for the dT exponent)")


def replay(path, p_on):
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    tw_ = Twin()
    for i, r in enumerate(rows):
        try:
            z, ta = float(r["T_case"]), float(r["T_amb"])
        except (TypeError, ValueError):
            continue
        fan = int(float(r["fan"])) if r.get("fan") not in (None, "", "nan") else 0
        o = tw_.step(1.0, p_on if r["drv_on"] == "1" else 0.0, ta, z, min(max(fan, 0), 2))
        if o and i % 60 == 0:
            print(f"{float(r['t_s'])/60:6.1f} min drv={r['drv_on']} fan={fan} Tc {z:6.2f}->{o['t_c']:6.2f} "
                  f"Tw {o['t_w']:6.2f} R_ca {o['r_ca']:5.2f}±{o['r_ca_sigma']:.2f} (now {o['r_ca_now']:5.2f})")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="?")
    ap.add_argument("--p", type=float, default=1.9)
    ap.add_argument("--validate", action="store_true")
    a = ap.parse_args()
    if a.validate:
        validate()
    elif a.csv:
        replay(a.csv, a.p)
    else:
        demo_icepak()
