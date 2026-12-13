"""
Fit the fan conductance gain of the cooling twin from the Icepak fan sweeps.

Usage:  python fit_fan.py [--v50 1.0] [--v100 2.0] [--n-fixed 0.6] [--r-nat 9.077]
        python fit_fan.py --synthetic            # self-test on fabricated data (no files read)
        python fit_fan.py --csv a.csv b.csv      # explicit input files

Model (case -> ambient, radiation + natural convection kept constant, forced convection
added in parallel, Churchill-Bernstein / Hilpert-like h ~ v^n with n = 0.5 .. 0.8):
    R_ca(v)   = 1 / (G_nat + c * v^n),        G_nat = 1 / R_ca(natural convection)
    gain(v)   = R_ca_nat / R_ca(v) = 1 + a * v^n,   a = c * R_ca_nat
gain is exactly the twin's fan_gain[] (conductance multiplier, firmware twin.h).
With one trustworthy speed only, n is fixed (--n-fixed) and a is solved from that point;
with >= 2 speeds a and n are least-squares fitted (n bounded 0.3 .. 1.0).

Inputs (ansys/results): fan_sweep.csv + sweep_ext_speed.csv (cross-flow, used for the fit),
sweep_ext_axial.csv and sweep_ext_power.csv (reported, not fitted). Rows whose temperature
triple is identical to an earlier row (fan_sweep.py bug: unsolved speeds re-read the first
variation) or exact duplicates are dropped with a warning.
Outputs: ansys/results/fan_gain_fit.json, fan_gain_fit.h (C snippet), fan_gain_fit.png
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
RES = ROOT / "ansys" / "results"
R_NAT_DEFAULT = (57.587 - 22.005) / 3.92     # Motor_v2 steady natural convection [K/W]


def load_rows(paths):
    """Read sweep CSVs -> list of dict(v, R_ca, src, key). Drops duplicates with a warning."""
    rows, seen_T, seen_full = [], {}, set()
    for p in paths:
        p = Path(p)
        if not p.exists():
            continue
        with open(p, encoding="utf-8") as f:
            for r in csv.DictReader(f):
                try:
                    v = float(r["v_mps"])
                    tw, tc, ta = (float(r[k]) for k in ("T_winding", "T_case", "T_ambient"))
                    pw = float(r.get("P_W") or 3.92)
                except (KeyError, ValueError):
                    print(f"WARN {p.name}: unreadable row {r}")
                    continue
                if str(r.get("solve_ok", "True")).lower() in ("false", "0"):
                    print(f"WARN {p.name}: v={v} solve_ok=False -> dropped")
                    continue
                full = (round(v, 6), round(tw, 3), round(tc, 3), round(ta, 3), round(pw, 3))
                if full in seen_full:
                    print(f"WARN {p.name}: exact duplicate row v={v} -> dropped")
                    continue
                seen_full.add(full)
                tkey = (round(tw, 3), round(tc, 3), round(ta, 3), round(pw, 3))
                if tkey in seen_T and not math.isclose(seen_T[tkey], v):
                    print(f"WARN {p.name}: v={v} has the SAME temperatures as v={seen_T[tkey]} "
                          f"(stale variation read) -> dropped")
                    continue
                seen_T.setdefault(tkey, v)
                rows.append({"v": v, "R_ca": (tc - ta) / pw, "P": pw, "src": p.name})
    # several valid results for the same speed (e.g. fan_sweep + sweep_ext): average
    by_v = {}
    for r in rows:
        by_v.setdefault((round(r["v"], 6), round(r["P"], 3)), []).append(r)
    out = []
    for (v, pw), rs in sorted(by_v.items()):
        if len(rs) > 1:
            spread = max(x["R_ca"] for x in rs) - min(x["R_ca"] for x in rs)
            print(f"INFO v={v}: {len(rs)} results (spread {spread:.3f} K/W) -> averaged")
        out.append({"v": v, "P": pw, "R_ca": float(np.mean([x["R_ca"] for x in rs])),
                    "src": "+".join(sorted({x["src"] for x in rs}))})
    return out


def fit(v, R, r_nat, n_fixed):
    """Return dict(a, n, c, G_nat, rmse_gain, mode)."""
    v, R = np.asarray(v, float), np.asarray(R, float)
    m = v > 0
    v, R = v[m], R[m]
    gain = r_nat / R
    if len(v) == 0:
        raise SystemExit("no usable forced-convection rows (v > 0)")
    if len(v) == 1 or np.ptp(v) < 1e-9:
        n = n_fixed
        a = float(np.mean((gain - 1) / v ** n))
        mode = f"1 speed -> n fixed at {n}"
    else:
        from scipy.optimize import curve_fit
        model = lambda vv, a, n: 1 + a * vv ** n
        (a, n), _ = curve_fit(model, v, gain, p0=(0.7, 0.6), bounds=([0, 0.3], [20, 1.0]))
        a, n = float(a), float(n)
        mode = f"{len(v)} speeds -> a, n fitted"
    pred = 1 + a * v ** n
    return {"a": a, "n": n, "c_W_per_K": a / r_nat, "G_nat_W_per_K": 1 / r_nat,
            "rmse_gain": float(np.sqrt(np.mean((pred - gain) ** 2))), "mode": mode,
            "points": [{"v_mps": float(x), "R_ca": float(y), "gain": float(g)}
                       for x, y, g in zip(v, R, gain)]}


def gain_of(v, a, n):
    return 1.0 + a * np.asarray(v, float) ** n


def c_snippet(res, v50, v100, table_v):
    a, n = res["a"], res["n"]
    g = [1.0, float(gain_of(v50, a, n)), float(gain_of(v100, a, n))]
    lines = [
        "/* fan_gain_fit.h - generated by model/fit_fan.py, do not edit by hand.",
        f" * Icepak fit: gain(v) = 1 + {a:.4f} * v^{n:.3f}   (R_ca_nat = {res['r_nat']:.3f} K/W,",
        f" *   {res['mode']}, rmse {res['rmse_gain']:.4f})",
        f" * Assumed air speed at the motor: 50 % -> {v50:g} m/s, 100 % -> {v100:g} m/s */",
        "#ifndef FAN_GAIN_FIT_H",
        "#define FAN_GAIN_FIT_H",
        "",
        "/* conductance multiplier per fan mode {off, 50 %, 100 %} -> twin_params_t.fan_gain[] */",
        f"#define FAN_GAIN_INIT  {{ {g[0]:.3f}f, {g[1]:.3f}f, {g[2]:.3f}f }}",
        "",
        "/* gain vs air speed lookup (linear interpolation; v in m/s) */",
        f"#define FAN_GAIN_LUT_N  {len(table_v)}",
        "static const float fan_gain_lut_v[FAN_GAIN_LUT_N] = { "
        + ", ".join(f"{x:.2f}f" for x in table_v) + " };",
        "static const float fan_gain_lut_g[FAN_GAIN_LUT_N] = { "
        + ", ".join(f"{float(gain_of(x, a, n)):.3f}f" for x in table_v) + " };",
        "",
        "#endif /* FAN_GAIN_FIT_H */",
        "",
    ]
    return "\n".join(lines), g


def plot(res, rows, extra, out_png, v50, v100):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    a, n, r_nat = res["a"], res["n"], res["r_nat"]
    vmax = max([5.0, v100] + [r["v"] for r in rows])
    vv = np.linspace(0, vmax * 1.05, 200)
    fig, ax = plt.subplots(1, 2, figsize=(10, 4))
    ax[0].plot(vv, gain_of(vv, a, n), color="#1f6feb", lw=2, label=f"fit 1 + {a:.3f} v^{n:.2f}")
    ax[0].scatter([r["v"] for r in rows], [r_nat / r["R_ca"] for r in rows], color="#111",
                  zorder=3, label="Icepak cross-flow")
    for lab, rs, mk in extra:
        if rs:
            ax[0].scatter([r["v"] for r in rs], [r_nat / r["R_ca"] for r in rs], marker=mk,
                          zorder=3, label=lab)
    for v, lab in ((v50, "50 %"), (v100, "100 %")):
        ax[0].axvline(v, color="#999", ls=":", lw=1)
        ax[0].annotate(lab, (v, 1.0), textcoords="offset points", xytext=(3, 4), fontsize=8)
    ax[0].set_xlabel("air speed v [m/s]")
    ax[0].set_ylabel("fan gain = R_ca,nat / R_ca(v)")
    ax[0].legend(fontsize=8, frameon=False)
    ax[0].grid(alpha=0.3)
    ax[1].plot(vv, r_nat / gain_of(vv, a, n), color="#1f6feb", lw=2, label="fit")
    ax[1].scatter([r["v"] for r in rows], [r["R_ca"] for r in rows], color="#111", zorder=3,
                  label="Icepak")
    ax[1].axhline(r_nat, color="#999", ls="--", lw=1, label=f"natural {r_nat:.2f} K/W")
    ax[1].set_xlabel("air speed v [m/s]")
    ax[1].set_ylabel("R_ca [K/W]")
    ax[1].legend(fontsize=8, frameon=False)
    ax[1].grid(alpha=0.3)
    fig.suptitle(f"17HS4023 case->ambient vs fan speed ({res['mode']})", fontsize=10)
    fig.tight_layout()
    fig.savefig(out_png, dpi=130)
    plt.close(fig)


def synthetic_rows(r_nat, a=0.85, n=0.62, noise=0.01, seed=1):
    """Fabricated sweep incl. a stale duplicate row - the fit must recover a, n."""
    rng = np.random.default_rng(seed)
    path = Path(__file__).resolve().parent / "_synthetic_fan_sweep.csv"
    speeds = [0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 2.5, 3.5, 5.0]
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["v_mps", "solve_ok", "T_winding", "T_case", "T_ambient"])
        first = None
        for v in speeds:
            R = r_nat / (1 + a * v ** n) * (1 + noise * rng.standard_normal())
            tc = 22.0 + 3.92 * R
            row = [v, True, round(tc + 3.92 * 1.38, 3), round(tc, 3), 22.0]
            first = first or row
            w.writerow(row)
        w.writerow([6.0, True] + first[2:])          # stale duplicate -> must be dropped
    return path, a, n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", nargs="*", help="input CSVs (default: fan_sweep + sweep_ext_speed)")
    ap.add_argument("--v50", type=float, default=1.0, help="air speed at the motor, fan 50 %% [m/s]")
    ap.add_argument("--v100", type=float, default=2.0, help="air speed at the motor, fan 100 %% [m/s]")
    ap.add_argument("--r-nat", type=float, default=R_NAT_DEFAULT, help="natural-convection R_ca [K/W]")
    ap.add_argument("--n-fixed", type=float, default=0.6, help="exponent used when only 1 speed")
    ap.add_argument("--table", type=float, nargs="+", default=[0, 0.5, 1, 1.5, 2, 3, 4, 5])
    ap.add_argument("--synthetic", action="store_true", help="self-test on fabricated data")
    ap.add_argument("--out-dir", default=str(RES))
    args = ap.parse_args()

    out = Path(args.out_dir)
    if args.synthetic:
        path, a_true, n_true = synthetic_rows(args.r_nat)
        rows = load_rows([path])
        path.unlink()
        res = fit([r["v"] for r in rows], [r["R_ca"] for r in rows], args.r_nat, args.n_fixed)
        print(f"synthetic truth a={a_true} n={n_true} -> fit a={res['a']:.3f} n={res['n']:.3f} "
              f"rmse={res['rmse_gain']:.4f} ({len(rows)} rows kept)")
        ok = abs(res["a"] - a_true) < 0.1 and abs(res["n"] - n_true) < 0.08 and len(rows) == 9
        print("SYNTHETIC TEST", "PASS" if ok else "FAIL")
        res["r_nat"] = args.r_nat
        plot(res, rows, [], out / "fan_gain_fit_synthetic.png", args.v50, args.v100)
        print("plot ->", out / "fan_gain_fit_synthetic.png")
        sys.exit(0 if ok else 1)

    srcs = args.csv or [RES / "fan_sweep.csv", RES / "sweep_ext_speed.csv"]
    rows = load_rows(srcs)
    print("rows used:", [(r["v"], round(r["R_ca"], 3), r["src"]) for r in rows])
    res = fit([r["v"] for r in rows], [r["R_ca"] for r in rows], args.r_nat, args.n_fixed)
    res["r_nat"] = args.r_nat
    snippet, g = c_snippet(res, args.v50, args.v100, args.table)
    axial = load_rows([RES / "sweep_ext_axial.csv"]) if not args.csv else []
    power = load_rows([RES / "sweep_ext_power.csv"]) if not args.csv else []

    print(f"fit ({res['mode']}): gain(v) = 1 + {res['a']:.4f} * v^{res['n']:.3f}"
          f"   i.e. R_ca(v) = 1/({res['G_nat_W_per_K']:.4f} + {res['c_W_per_K']:.4f} v^{res['n']:.3f})"
          f"   rmse(gain) {res['rmse_gain']:.4f}")
    print(f"fan_gain {{off, 50 % @ {args.v50} m/s, 100 % @ {args.v100} m/s}} = "
          f"{{{g[0]:.3f}, {g[1]:.3f}, {g[2]:.3f}}}")
    for r in axial:
        print(f"axial  v={r['v']}: R_ca {r['R_ca']:.3f}  gain {args.r_nat / r['R_ca']:.3f} "
              f"(cross-flow fit {float(gain_of(r['v'], res['a'], res['n'])):.3f})")

    out.mkdir(parents=True, exist_ok=True)
    doc = {"model": "gain(v) = 1 + a*v^n ;  R_ca(v) = 1/(G_nat + c*v^n)", **res,
           "v50_mps": args.v50, "v100_mps": args.v100,
           "fan_gain": {"off": g[0], "50": g[1], "100": g[2]},
           "lookup": [{"v_mps": v, "gain": float(gain_of(v, res["a"], res["n"]))} for v in args.table],
           "sources": [str(Path(s).name) for s in srcs],
           "axial": [{"v_mps": r["v"], "R_ca": r["R_ca"]} for r in axial],
           "warning": None if len(rows) >= 3 else
           "fewer than 3 speeds - exponent not identified, rerun after the sweep finishes"}
    (out / "fan_gain_fit.json").write_text(json.dumps(doc, indent=2), encoding="utf-8")
    (out / "fan_gain_fit.h").write_text(snippet, encoding="utf-8")
    plot(res, rows, [("Icepak axial (-X)", axial, "^")], out / "fan_gain_fit.png", args.v50, args.v100)
    print(snippet)
    print("wrote", out / "fan_gain_fit.json", "|", out / "fan_gain_fit.h", "|", out / "fan_gain_fit.png")
    if power:
        print("power check (v, P, R_ca):", [(r["v"], r["P"], round(r["R_ca"], 3)) for r in power])


if __name__ == "__main__":
    main()
