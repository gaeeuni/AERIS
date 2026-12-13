"""
Alpha/beta temperature-shape map for the 3D twin viewer.

Usage (self test):   python field_map.py [path/to/alpha_beta.npz]

The temperature at any point p is reconstructed from the three lumped twin temperatures:

    T(p) = T_amb + alpha(p) * (T_c - T_amb) + beta(p) * (T_w - T_c)

alpha/beta come from viewer/alpha_beta.npz (arrays points (N,3) [mm], alpha (N,), beta (N,)),
created by model/build_alpha_beta.py from the exported Icepak fields (per-point least squares).
Optional regime maps alpha_off/beta_off (fan off, natural convection) and alpha_on/beta_on
(fan on, forced flow) are used by the viewer according to the logged fan mode.
If that file is missing an analytic placeholder is used (alpha = 1 / beta = 0 on the case,
beta rising smoothly to 1 at the winding-core centre, shaft cooling off like a fin).
"""
from __future__ import annotations

from pathlib import Path

import numpy as np

from motor_geometry import CORE_X0, CORE_X1, R_CORE

DEFAULT_NPZ = Path(__file__).resolve().parent / "alpha_beta.npz"


def analytic_alpha_beta(points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Placeholder shape functions (no Icepak data needed)."""
    x, y, z = points[:, 0], points[:, 1], points[:, 2]
    r = np.hypot(y, z)
    xc, hx = 0.5 * (CORE_X0 + CORE_X1), 0.5 * (CORE_X1 - CORE_X0)
    in_core = (x >= CORE_X0 - 1e-6) & (x <= CORE_X1 + 1e-6) & (r <= R_CORE + 1e-6)

    # distance from the winding-core volume (0 inside)
    dx = np.maximum(np.abs(x - xc) - hx, 0.0)
    dr = np.maximum(r - R_CORE, 0.0)
    d_core = np.hypot(dx, dr)

    beta_edge = 0.08                                        # small step across the slot liner
    rho2 = (r / R_CORE) ** 2 + ((x - xc) / hx) ** 2         # 0 at the centre, ~1 on the core edge
    beta = np.where(in_core, beta_edge + (1 - beta_edge) * np.clip(1 - rho2, 0, 1) ** 1.2,
                    beta_edge * np.exp(-d_core / 4.0))

    # body/case ~ isothermal at T_c (alpha = 1); boss and shaft act as a fin in front of x = 0
    alpha = np.where(x < 0, np.exp(np.minimum(x, 0) / 40.0), 1.0)
    return alpha.astype(float), beta.astype(float)


def _knn(src: np.ndarray, pts: np.ndarray, k: int) -> tuple[np.ndarray, np.ndarray]:
    """k nearest neighbours of pts in src -> (dist, idx), both (M, k).

    Uses scipy's cKDTree when available; otherwise a chunked numpy brute-force search
    (scipy is not a pyvista dependency)."""
    try:
        from scipy.spatial import cKDTree
    except ImportError:
        cKDTree = None
    if cKDTree is not None:
        dist, idx = cKDTree(src).query(pts, k=k)
        if k == 1:
            dist, idx = dist[:, None], idx[:, None]
        return np.asarray(dist), np.asarray(idx)
    dist = np.empty((len(pts), k))
    idx = np.empty((len(pts), k), dtype=int)
    step = max(1, 2_000_000 // max(len(src), 1))      # keep the distance block ~16 MB
    for i in range(0, len(pts), step):
        d2 = ((pts[i:i + step, None, :] - src[None, :, :]) ** 2).sum(axis=2)
        part = np.argpartition(d2, k - 1, axis=1)[:, :k] if k < len(src) else             np.tile(np.arange(len(src)), (len(d2), 1))
        pd = np.take_along_axis(d2, part, axis=1)
        order = np.argsort(pd, axis=1)
        idx[i:i + step] = np.take_along_axis(part, order, axis=1)
        dist[i:i + step] = np.sqrt(np.take_along_axis(pd, order, axis=1))
    return dist, idx


def load_alpha_beta_maps(points: np.ndarray, npz_path: Path | str | None = None, k: int = 4
                         ) -> tuple[dict[str, tuple[np.ndarray, np.ndarray]], str]:
    """All alpha/beta maps at `points` (mm): {'global': (a, b), ['off': ..., 'on': ...]} + description.

    'global' = alpha/beta (fit over every tag); 'off'/'on' = optional fan-off / fan-on regime maps
    (alpha_off/beta_off, alpha_on/beta_on written by build_alpha_beta.py). Values are inverse-
    distance weighted from the k nearest Icepak points; mesh points further than 3 mm from any
    Icepak point fall back to the analytic map."""
    path = Path(npz_path) if npz_path else DEFAULT_NPZ
    if not path.is_file():
        a, b = analytic_alpha_beta(points)
        return {"global": (a, b)}, "analytic placeholder (alpha_beta.npz not found)"

    d = np.load(path)
    src_all = np.asarray(d["points"], float)
    names = [("global", "alpha", "beta")] + [(n, f"alpha_{n}", f"beta_{n}") for n in ("off", "on")
                                             if f"alpha_{n}" in d.files and f"beta_{n}" in d.files]
    ok = np.all(np.isfinite(src_all), axis=1)
    for _, ka, kb in names:
        ok &= np.isfinite(np.asarray(d[ka], float).ravel()) & np.isfinite(np.asarray(d[kb], float).ravel())
    src = src_all[ok]
    kk = min(k, len(src))
    dist, idx = _knn(src, np.asarray(points, float), kk)
    w = 1.0 / np.maximum(dist, 1e-3) ** 2
    w /= w.sum(axis=1, keepdims=True)
    far = dist[:, 0] > 3.0
    fa, fb = analytic_alpha_beta(points[far]) if far.any() else (None, None)
    maps = {}
    for name, ka, kb in names:
        sa = np.asarray(d[ka], float).ravel()[ok]
        sb = np.asarray(d[kb], float).ravel()[ok]
        alpha = (w * sa[idx]).sum(axis=1)
        beta = (w * sb[idx]).sum(axis=1)
        if far.any():
            alpha[far], beta[far] = fa, fb
        maps[name] = (alpha, beta)
    synth = "synthetic" in d.files and bool(np.asarray(d["synthetic"]).any())
    tag = " SYNTHETIC test map" if synth else ""
    ntag = f", {int(d['n_tags'])} Icepak tags" if "n_tags" in d.files and not synth else ""
    reg = ", maps " + "/".join(maps) if len(maps) > 1 else ""
    return maps, (f"{path.name}{tag} ({len(src)} pts{ntag}{reg}, {far.mean() * 100:.0f}% of mesh "
                  f"pts analytic)")


def load_alpha_beta(points: np.ndarray, npz_path: Path | str | None = None, k: int = 4
                    ) -> tuple[np.ndarray, np.ndarray, str]:
    """Global alpha, beta at `points` (mm) and a short description of the source."""
    maps, desc = load_alpha_beta_maps(points, npz_path, k)
    a, b = maps["global"]
    return a, b, desc


def regime_for_fan(fan_mode: int, maps: dict) -> str:
    """Map key for a firmware fan mode (0 off, 1 = 50 %, 2 = 100 %); 'global' if no regime maps."""
    key = "on" if fan_mode > 0 else "off"
    return key if key in maps else "global"


def temperature(alpha, beta, t_amb: float, t_c: float, t_w: float) -> np.ndarray:
    return t_amb + alpha * (t_c - t_amb) + beta * (t_w - t_c)


if __name__ == "__main__":
    import sys

    from motor_geometry import MONITORS

    p = np.array([MONITORS["T_winding"], MONITORS["T_case"], [-26, 0, 0]], float)
    maps, desc = load_alpha_beta_maps(p, sys.argv[1] if len(sys.argv) > 1 else None)
    print("source:", desc)
    for key, (a, b) in maps.items():
        print(f" map '{key}'")
        for name, ai, bi in zip(["winding", "case NTC", "shaft tip"], a, b):
            print(f"  {name:10s} alpha {ai:.3f} beta {bi:.3f}  T(Ta=22,Tc=57.6,Tw=63) = "
                  f"{temperature(ai, bi, 22, 57.6, 63):.2f}")
