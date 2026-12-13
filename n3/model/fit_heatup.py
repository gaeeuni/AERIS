"""
First RC fit of an Icepak (or measured) heat-up curve.

Run:  python fit_heatup.py [csv] [--power 3.92] [--scale-to 2.7]
Fits the case-temperature rise with a 1st-order model  dT(t) = P*R*(1 - exp(-t/tau))
and the winding-case offset at the end, prints R_ca, C, tau, R_wc, writes
  <csv stem>_fit.json
and, with --scale-to, a power-scaled prediction CSV (rise * P_new/P) for the PC logger overlay.
(The 2-node observer model for N3 is fitted in phase 4; this is the quick first estimate.)
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.optimize import curve_fit

DEFAULT = Path(__file__).resolve().parent.parent / "ansys" / "results" / "heatup_Motor_v2_HeatUp.csv"


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="?", default=str(DEFAULT))
    ap.add_argument("--power", type=float, default=3.92)
    ap.add_argument("--scale-to", type=float)
    args = ap.parse_args()

    path = Path(args.csv)
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    t = np.array([float(r["time_s"]) for r in rows])
    tc = np.array([float(r["T_case"]) for r in rows])
    tw = np.array([float(r["T_winding"]) for r in rows])
    ta = np.array([float(r["T_ambient"]) for r in rows])
    rise = tc - ta[0]

    model = lambda tt, dt_inf, tau: dt_inf * (1 - np.exp(-tt / tau))
    (dt_inf, tau), _ = curve_fit(model, t, rise, p0=(rise[-1] * 1.1, 900.0))
    rmse = float(np.sqrt(np.mean((model(t, dt_inf, tau) - rise) ** 2)))
    r_ca = dt_inf / args.power
    fit = {
        "source": path.name, "power_W": args.power,
        "dT_case_inf_K": round(dt_inf, 2), "tau_s": round(tau, 1), "tau_min": round(tau / 60, 1),
        "R_ca_K_per_W": round(r_ca, 3), "C_J_per_K": round(tau / r_ca, 1),
        "R_wc_K_per_W_end": round(float(tw[-1] - tc[-1]) / args.power, 3),
        "fit_rmse_K": round(rmse, 3),
    }
    print(json.dumps(fit, indent=2))
    path.with_name(path.stem + "_fit.json").write_text(json.dumps(fit, indent=2), encoding="utf-8")

    if args.scale_to:
        k = args.scale_to / args.power
        out = path.with_name(f"{path.stem}_scaled_{str(args.scale_to).replace('.', 'p')}W.csv")
        with open(out, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["time_s", "T_winding", "T_case", "T_ambient"])
            for i in range(len(t)):
                w.writerow([t[i], ta[0] + (tw[i] - ta[0]) * k, ta[0] + rise[i] * k, ta[i]])
        print("scaled prediction:", out)


if __name__ == "__main__":
    main()
