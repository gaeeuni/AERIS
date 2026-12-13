"""
Build the viewer's alpha/beta temperature map from exported Icepak fields.

Usage:  python build_alpha_beta.py                       # real: ansys/results/fields -> viewer/alpha_beta.npz
        python build_alpha_beta.py --synthetic           # self-test on fabricated fields (temp dir)
        python build_alpha_beta.py --fields DIR --out FILE.npz

Contract (see ansys/sweep_ext.py):
  fields/<tag>.csv   x_mm,y_mm,z_mm,T_C   (same fixed point set for every tag)
  fields/<tag>.json  {"tag","design","setup","v_mps","power_W","T_winding","T_case","T_ambient",["time_s"]}
  viewer/alpha_beta.npz   points (N,3) [mm], alpha (N,), beta (N,)   such that
      T(p) = T_amb + alpha(p) * (T_c - T_amb) + beta(p) * (T_w - T_c)
alpha, beta are fitted per point by least squares over all tags (T_c, T_w, T_amb from the
monitors in the json). Extra arrays: rmse_K (N,), n_tags, tags, cond (design-matrix condition).

Regime maps (optional, backward compatible - readers that only know alpha/beta still work):
  alpha_off, beta_off, rmse_off, cond_off, tags_off   fit over the fan-OFF tags (natural convection)
  alpha_on,  beta_on,  rmse_on,  cond_on,  tags_on    fit over the fan-ON tags (v_mps > 0)
  tag_regime (K,)  'off' / 'on' / 'global' for every tag of the global fit
The global alpha/beta (all tags) stays the default. Regime rule (regime_of): v_mps > 0 -> 'on';
v_mps == 0 in a natural-convection design -> 'off'; v_mps == 0 in a FAN design (zero-velocity
inlet face acts as a wall + ZeroEquation turbulence, see ansys/results/sweep_ext_power.csv note)
is neither: such tags only enter the global fit. Reason (real 27-tag set): one global map leaves
0.91 K max error / 0.47 K per-point RMSE on the shaft tip (fin efficiency depends on the flow),
the split maps bring that to 0.14 K (off) / 0.44 K (on), RMSE max 0.08 / 0.21 K.

  --loo TAG[,TAG..]  refit without each tag and report the prediction error at it.

--synthetic fabricates a plausible field set from the 2-node twin model (R_wc 1.376 K/W,
C_w 30 J/K, C_c 90 J/K, R_ca 9.08 K/W, fan gains, steady + heat-up snapshots) on the
sweep_ext point set, writes it to a temp dir, runs the SAME pipeline and checks that the known
alpha/beta are recovered. The synthetic npz goes to the temp dir; it is copied to
viewer/alpha_beta.npz only if that file does not exist yet, and then carries a 'synthetic'
array (True) so the viewer can show a SYNTHETIC banner. Real data never carries 'synthetic'.
"""
import argparse
import csv
import json
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
FIELDS = ROOT / "ansys" / "results" / "fields"
VIEWER_NPZ = ROOT / "viewer" / "alpha_beta.npz"

# 2-node twin parameters (Icepak fit, see project notes)
R_WC, C_W, C_C, R_CA, P_NOM, T_AMB = 1.376, 30.0, 90.0, 9.08, 3.92, 22.0


# ----------------------------------------------------------------------------------------
# reading + fitting (the real pipeline)
# ----------------------------------------------------------------------------------------
def read_fields(fdir):
    """-> points (N,3), T (K tags, N), meta list. Fails if the point sets differ."""
    fdir = Path(fdir)
    tags = sorted(p.stem for p in fdir.glob("*.json") if (fdir / f"{p.stem}.csv").exists())
    if not tags:
        raise SystemExit(f"no <tag>.csv + <tag>.json pairs in {fdir}")
    pts0, Ts, metas = None, [], []
    for tag in tags:
        meta = json.loads((fdir / f"{tag}.json").read_text(encoding="utf-8"))
        with open(fdir / f"{tag}.csv", encoding="utf-8") as f:
            r = csv.reader(f)
            head = next(r)
            if [h.strip() for h in head[:4]] != ["x_mm", "y_mm", "z_mm", "T_C"]:
                raise SystemExit(f"{tag}.csv: bad header {head}")
            a = np.array([[float(x) for x in row[:4]] for row in r if row])
        if pts0 is None:
            pts0 = a[:, :3]
        elif a.shape[0] != pts0.shape[0] or np.max(np.abs(a[:, :3] - pts0)) > 1e-3:
            raise SystemExit(f"{tag}.csv: point set differs from {tags[0]}.csv")
        Ts.append(a[:, 3])
        metas.append(meta)
    return pts0, np.array(Ts), metas


def fit_alpha_beta(T, metas):
    """Per-point LS of T - T_amb = alpha*dc + beta*dw over tags. NaN-safe."""
    dc = np.array([m["T_case"] - m["T_ambient"] for m in metas])
    dw = np.array([m["T_winding"] - m["T_case"] for m in metas])
    ta = np.array([m["T_ambient"] for m in metas])
    A = np.c_[dc, dw]                                    # (K, 2)
    Y = T - ta[:, None]                                  # (K, N)
    K, N = Y.shape
    cond = float(np.linalg.cond(A)) if K >= 2 else float("inf")
    if K < 2 or not np.isfinite(cond) or cond > 1e6:
        raise SystemExit(f"design matrix singular (K={K}, cond={cond:.3g}): need tags with "
                         f"different (T_w-T_c)/(T_c-T_amb) ratios, e.g. transient snapshots")
    coef = np.full((2, N), np.nan)
    good = np.all(np.isfinite(Y), axis=0)
    if good.any():
        coef[:, good] = np.linalg.lstsq(A, Y[:, good], rcond=None)[0]
    for j in np.where(~good)[0]:                         # points missing in some tags
        m = np.isfinite(Y[:, j])
        if m.sum() >= 2 and np.linalg.matrix_rank(A[m]) == 2:
            coef[:, j] = np.linalg.lstsq(A[m], Y[m, j], rcond=None)[0]
    pred = A @ np.nan_to_num(coef)
    rmse = np.sqrt(np.nanmean((pred - Y) ** 2, axis=0))
    rmse[~np.isfinite(coef[0])] = np.nan
    return coef[0], coef[1], rmse, cond


def regime_of(meta):
    """'on' (forced flow), 'off' (natural convection) or 'global' (only in the global fit)."""
    v = float(meta.get("v_mps", 0.0) or 0.0)
    if v > 0:
        return "on"
    if "fan" in str(meta.get("design", "")).lower():
        return "global"          # v = 0 in a fan design: inlet face = wall, not the real fan-off
    return "off"


def rmse_stats(rmse, pts, label=""):
    j = int(np.nanargmax(rmse))
    print(f"{label}rmse median {np.nanmedian(rmse):.4f} K, p95 {np.nanpercentile(rmse, 95):.4f} K, "
          f"max {rmse[j]:.4f} K at ({pts[j, 0]:g}, {pts[j, 1]:g}, {pts[j, 2]:g}) mm")


def predict(alpha, beta, meta):
    return (meta["T_ambient"] + alpha * (meta["T_case"] - meta["T_ambient"])
            + beta * (meta["T_winding"] - meta["T_case"]))


def leave_one_out(T, metas, pts, loo_tags):
    """Refit without each tag (global and, if applicable, its regime) and report the error."""
    tags = [m.get("tag", "") for m in metas]
    reg = [regime_of(m) for m in metas]
    for lt in loo_tags:
        if lt not in tags:
            print(f"LOO {lt}: tag not found")
            continue
        k = tags.index(lt)
        sets = [("global", [i for i in range(len(tags)) if i != k])]
        if reg[k] in ("on", "off"):
            sets.append((reg[k], [i for i in range(len(tags)) if i != k and reg[i] == reg[k]]))
        for name, idx in sets:
            a, b, _, c = fit_alpha_beta(T[idx], [metas[i] for i in idx])
            e = np.abs(predict(a, b, metas[k]) - T[k])
            j = int(np.nanargmax(e))
            print(f"LOO {lt:36s} [{name:6s} {len(idx):2d} tags, cond {c:5.1f}]  max {e[j]:.3f} K at "
                  f"({pts[j, 0]:g}, {pts[j, 1]:g}, {pts[j, 2]:g}), mean {np.nanmean(e):.3f} K")


def save_npz(path, pts, alpha, beta, rmse, cond, metas, synthetic, regimes=None):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    arrays = dict(points=pts.astype(np.float32), alpha=alpha.astype(np.float32),
                  beta=beta.astype(np.float32), rmse_K=rmse.astype(np.float32),
                  n_tags=np.array(len(metas)), cond=np.array(cond),
                  tags=np.array([m.get("tag", "") for m in metas]),
                  tag_regime=np.array([regime_of(m) for m in metas]))
    for name, (a, b, r, c, tg) in (regimes or {}).items():
        arrays.update({f"alpha_{name}": a.astype(np.float32), f"beta_{name}": b.astype(np.float32),
                       f"rmse_{name}": r.astype(np.float32), f"cond_{name}": np.array(c),
                       f"tags_{name}": np.array(tg)})
    if synthetic:
        arrays["synthetic"] = np.array([True])
    np.savez_compressed(path, **arrays)
    print(("SYNTHETIC " if synthetic else "") + f"npz -> {path}  ({len(pts)} points, {len(metas)} tags)")


def run(fdir, out, synthetic=False, loo=()):
    pts, T, metas = read_fields(fdir)
    alpha, beta, rmse, cond = fit_alpha_beta(T, metas)
    ok = np.isfinite(alpha)
    print(f"tags {len(metas)}, points {len(pts)} ({(~ok).sum()} without fit), cond(A) {cond:.1f}")
    print(f"alpha {np.nanmin(alpha):.3f}..{np.nanmax(alpha):.3f}   beta {np.nanmin(beta):.3f}.."
          f"{np.nanmax(beta):.3f}")
    rmse_stats(rmse, pts, "global: ")
    print(f"monitor points: winding alpha {alpha[0]:.3f} beta {beta[0]:.3f} (expect 1,1); "
          f"case alpha {alpha[1]:.3f} beta {beta[1]:.3f} (expect 1,0)")
    reg = np.array([regime_of(m) for m in metas])
    regimes = {}
    for name in ("off", "on"):
        idx = np.flatnonzero(reg == name)
        try:
            a, b, r, c = fit_alpha_beta(T[idx], [metas[i] for i in idx])
        except SystemExit as e:
            print(f"regime '{name}': no map ({e})")
            continue
        regimes[name] = (a, b, r, c, [metas[i].get("tag", "") for i in idx])
        print(f"regime '{name}': {len(idx)} tags, cond {c:.1f}")
        rmse_stats(r, pts, f"  {name}: ")
    if (reg == "global").any():
        print("global-only tags (not in a regime map): " + ", ".join(
            m.get("tag", "") for m, g in zip(metas, reg) if g == "global"))
    print("per-tag max|err| K (global / regime map):")
    for i, m in enumerate(metas):
        eg = np.nanmax(np.abs(predict(alpha, beta, m) - T[i]))
        er = (f"{np.nanmax(np.abs(predict(*regimes[reg[i]][:2], m) - T[i])):.3f}"
              if reg[i] in regimes else "  -  ")
        print(f"  {m.get('tag', ''):36s} {reg[i]:6s} {eg:.3f} / {er}")
    if loo:
        leave_one_out(T, metas, pts, loo)
    save_npz(out, pts, alpha, beta, rmse, cond, metas, synthetic, regimes)
    return pts, alpha, beta, rmse


# ----------------------------------------------------------------------------------------
# synthetic field set
# ----------------------------------------------------------------------------------------
def load_points():
    """Fixed point set: fields/points.csv if sweep_ext already wrote it, else regenerate."""
    pc = FIELDS / "points.csv"
    if pc.exists():
        with open(pc, encoding="utf-8") as f:
            r = csv.reader(f)
            next(r)
            return np.array([[float(x) for x in row[:3]] for row in r if row])
    sys.path.insert(0, str(ROOT / "ansys"))
    from sweep_ext import motor_points                   # same generator as the AEDT export
    return motor_points()[0]


def true_maps(p):
    """Plausible alpha/beta shape functions (monitors: winding (1,1), case (1,0))."""
    x, y, z = p[:, 0], p[:, 1], p[:, 2]
    r = np.hypot(y, z)
    sq = np.maximum(np.abs(y), np.abs(z))
    alpha = np.ones(len(p))
    beta = np.zeros(len(p))
    body = (x >= 0) & (x <= 23)
    core = body & (r < 15.5) & (x > 3) & (x < 20)
    shell = body & ~core
    beta[core] = (1 - 0.8 * (r[core] / 15.5) ** 2) * (1 - 0.5 * ((x[core] - 11.5) / 8.5) ** 2)
    beta[shell] = 0.12 * np.clip((21.15 - sq[shell]) / 5.65, 0, 1)
    alpha[body] += 0.03 * np.clip((21.15 - sq[body]) / 21.15, 0, 1)
    alpha[body & (x < 5)] -= 0.03 * (5 - x[body & (x < 5)]) / 5        # front cap a bit cooler
    boss = (x < 0) & (x >= -2)
    alpha[boss], beta[boss] = 0.93, 0.02
    shaft = x < -2
    alpha[shaft] = 0.9 * np.exp(-(-2 - x[shaft]) / 12.0)                 # fin decay along shaft
    return alpha, beta


def twin_snapshots():
    """(tag, v, P, t or None, Tw, Tc) from the 2-node model: steady + heat-up snapshots."""
    gains = {0.0: 1.0, 0.5: 1.52, 1.0: 1.79, 2.0: 2.05, 3.5: 2.3}
    out = []
    for v, g in gains.items():
        for P in ((P_NOM,) if v not in (0.0, 2.0) else (2.0, P_NOM, 6.0)):
            rca = R_CA / g
            tc = T_AMB + P * rca
            out.append((f"syn_v{v:g}_P{P:g}".replace(".", "p"), v, P, None, tc + P * R_WC, tc))
    for v in (0.0, 2.0):                                  # explicit Euler heat-up, dt 1 s
        g = gains[v]
        tw = tc = T_AMB
        snaps = {60, 300, 600, 1200, 1800}
        for k in range(1, 1801):
            q = (tw - tc) / R_WC
            tw += (P_NOM - q) / C_W
            tc += (q - g * (tc - T_AMB) / R_CA) / C_C
            if k in snaps:
                out.append((f"syn_v{v:g}_P3p92_t{k}".replace(".", "p"), v, P_NOM, k, tw, tc))
    return out


def write_synthetic(fdir, pts, noise=0.02, seed=0):
    rng = np.random.default_rng(seed)
    a_t, b_t = true_maps(pts)
    fdir.mkdir(parents=True, exist_ok=True)
    side = np.clip(-pts[:, 1] / 21.15, -1, 1)            # windward (-Y) side runs cooler with fan
    for tag, v, P, t, tw, tc in twin_snapshots():
        dc, dw = tc - T_AMB, tw - tc
        T = T_AMB + a_t * dc + b_t * dw - 0.01 * v * side * dc + noise * rng.standard_normal(len(pts))
        with open(fdir / f"{tag}.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["x_mm", "y_mm", "z_mm", "T_C"])
            for p, tt in zip(pts, T):
                w.writerow([f"{p[0]:g}", f"{p[1]:g}", f"{p[2]:g}", f"{tt:.4f}"])
        meta = {"tag": tag, "design": "SYNTHETIC_2node", "setup": "synthetic", "v_mps": v,
                "power_W": P, "T_winding": tw, "T_case": tc, "T_ambient": T_AMB}
        if t is not None:
            meta["time_s"] = t
        (fdir / f"{tag}.json").write_text(json.dumps(meta, indent=1), encoding="utf-8")
    return a_t, b_t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fields", default=str(FIELDS))
    ap.add_argument("--out", default=None, help="npz path (default viewer/alpha_beta.npz; "
                                                 "synthetic: temp dir)")
    ap.add_argument("--synthetic", action="store_true")
    ap.add_argument("--loo", default="", help="comma-separated tags for a leave-one-out check")
    args = ap.parse_args()
    loo = [t.strip() for t in args.loo.split(",") if t.strip()]

    if not args.synthetic:
        run(args.fields, args.out or VIEWER_NPZ, loo=loo)
        return

    tmp = Path(tempfile.mkdtemp(prefix="alpha_beta_synth_"))
    pts = load_points()
    a_t, b_t = write_synthetic(tmp / "fields", pts)
    print(f"SYNTHETIC field set: {len(list((tmp / 'fields').glob('*.csv')))} tags in {tmp / 'fields'}")
    out = Path(args.out) if args.out else tmp / "alpha_beta.npz"
    _, alpha, beta, _ = run(tmp / "fields", out, synthetic=True)
    ea, eb = np.nanmax(np.abs(alpha - a_t)), np.nanmax(np.abs(beta - b_t))
    print(f"recovery error vs truth: |d alpha| max {ea:.4f}, |d beta| max {eb:.4f}")
    ok = ea < 0.05 and eb < 0.1
    print("SYNTHETIC TEST", "PASS" if ok else "FAIL")
    if not VIEWER_NPZ.exists():
        import shutil
        VIEWER_NPZ.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(out, VIEWER_NPZ)
        print(f"viewer/alpha_beta.npz did not exist -> wrote SYNTHETIC placeholder {VIEWER_NPZ} "
              f"(has 'synthetic' array; rerun without --synthetic after the AEDT export)")
    else:
        print(f"{VIEWER_NPZ} exists -> left untouched")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
