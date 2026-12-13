"""
Procedural volume mesh of the 17HS4023 stepper (same geometry as the Icepak model).

Usage (self test, prints part statistics):   python motor_geometry.py

The geometry constants are imported from ../ansys/build_motor_model.py (that module imports
ansys.aedt.core at top level but never starts AEDT on import). If the import fails (PyAEDT not
installed, ...) the same constants are used from the fallback block below - keep them in sync.

All parts are built as hexahedral structured grids (O-grid between the round winding core and the
square body), merged into one UnstructuredGrid with cell data "part" (see PART_NAMES).
Units: mm, motor axis along +X, gravity -Z (Icepak coordinates).
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pyvista as pv

_ANSYS_DIR = Path(__file__).resolve().parent.parent / "ansys"
try:  # single source of truth: the Icepak build script
    sys.path.insert(0, str(_ANSYS_DIR))
    import build_motor_model as _bm  # noqa: E402

    W, L_FRONT, L_STATOR, L_REAR = _bm.W, _bm.L_FRONT, _bm.L_STATOR, _bm.L_REAR
    D_CORE, CORE_X0, CORE_X1 = _bm.D_CORE, _bm.CORE_X0, _bm.CORE_X1
    D_BOSS, L_BOSS, D_SHAFT, L_SHAFT = _bm.D_BOSS, _bm.L_BOSS, _bm.D_SHAFT, _bm.L_SHAFT
    MONITORS = {k: list(v) for k, v in _bm.MONITORS.items()}
    GEOMETRY_SOURCE = "ansys/build_motor_model.py"
except Exception:  # pragma: no cover - fallback copy of the constants (mm)
    W, L_FRONT, L_STATOR, L_REAR = 42.3, 5.0, 13.0, 5.0
    D_CORE, CORE_X0, CORE_X1 = 31.0, 3.0, 20.0
    D_BOSS, L_BOSS, D_SHAFT, L_SHAFT = 22.0, 2.0, 5.0, 24.0
    MONITORS = {"T_winding": [11.5, 0.0, 0.0], "T_case": [11.5, 0.0, 20.65],
                "T_ambient": [11.5, -42.3, -21.15]}
    GEOMETRY_SOURCE = "fallback constants in motor_geometry.py"
finally:
    if sys.path and sys.path[0] == str(_ANSYS_DIR):
        sys.path.pop(0)

L_BODY = L_FRONT + L_STATOR + L_REAR  # 23 mm
H = W / 2
R_CORE = D_CORE / 2

PART_NAMES = {0: "FrontCap", 1: "Stator", 2: "RearCap", 3: "WindingCore", 4: "Boss", 5: "Shaft"}
PART_IDS = {v: k for k, v in PART_NAMES.items()}


def _sweep(x: np.ndarray, s: np.ndarray, theta: np.ndarray, inner, outer) -> pv.StructuredGrid:
    """Hexahedral grid: for every axial station x and angle theta the radial parameter s in [0, 1]
    blends linearly from inner(theta) to outer(theta) (both return (y, z) arrays)."""
    iy, iz = inner(theta)
    oy, oz = outer(theta)
    X, S, I = np.meshgrid(x, s, np.arange(theta.size), indexing="ij")
    Y = (1 - S) * iy[I] + S * oy[I]
    Z = (1 - S) * iz[I] + S * oz[I]
    return pv.StructuredGrid(X, Y, Z)


def _circle(r: float):
    return lambda t: (r * np.cos(t), r * np.sin(t))


def _square(h: float):
    def f(t):
        k = h / np.maximum(np.abs(np.cos(t)), np.abs(np.sin(t)))
        return k * np.cos(t), k * np.sin(t)
    return f


def _axis(_t):
    return np.zeros_like(_t), np.zeros_like(_t)


def _stations(x0: float, x1: float, step: float = 1.0) -> np.ndarray:
    return np.linspace(x0, x1, max(2, int(round((x1 - x0) / step)) + 1))


def build_motor_mesh(n_theta: int = 96, radial_layers: int = 8) -> pv.UnstructuredGrid:
    """Volume mesh of all solid parts (FrontCap, Stator, RearCap, WindingCore, Boss, Shaft)."""
    n_theta -= n_theta % 8                      # keep the 4 square corners (45 deg) as nodes
    theta = np.linspace(0, 2 * np.pi, n_theta + 1)
    s_ring = np.linspace(0, 1, radial_layers + 1)
    s_disk = np.linspace(0, 1, radial_layers + 1) ** 0.8
    ring = lambda x0, x1: _sweep(_stations(x0, x1), s_ring, theta, _circle(R_CORE), _square(H))
    disk = lambda x0, x1, r: _sweep(_stations(x0, x1), s_disk, theta, _axis, _circle(r))

    pieces = [
        # front cap: square ring X 0..5 + solid disk in front of the core X 0..3
        ("FrontCap", ring(0.0, L_FRONT)), ("FrontCap", disk(0.0, CORE_X0, R_CORE)),
        ("Stator", ring(L_FRONT, L_FRONT + L_STATOR)),
        ("RearCap", ring(L_FRONT + L_STATOR, L_BODY)), ("RearCap", disk(CORE_X1, L_BODY, R_CORE)),
        ("WindingCore", disk(CORE_X0, CORE_X1, R_CORE)),
        ("Boss", disk(-L_BOSS, 0.0, D_BOSS / 2)),
        ("Shaft", _sweep(_stations(-L_BOSS - L_SHAFT, -L_BOSS, 1.5), np.linspace(0, 1, 4),
                         np.linspace(0, 2 * np.pi, 33), _axis, _circle(D_SHAFT / 2))),
    ]
    grids = []
    for name, g in pieces:
        u = g.cast_to_unstructured_grid()
        u.cell_data["part"] = np.full(u.n_cells, PART_IDS[name], dtype=np.int32)
        grids.append(u)
    mesh = pv.merge(grids, merge_points=False)
    mesh.cell_data["part"] = mesh.cell_data["part"].astype(np.int32)
    return mesh


def motor_outline() -> pv.PolyData:
    """Feature edges of the outer motor envelope (body box, boss, shaft) for a wireframe overlay."""
    body = pv.Box(bounds=(0, L_BODY, -H, H, -H, H))
    boss = pv.Cylinder(center=(-L_BOSS / 2, 0, 0), direction=(1, 0, 0), radius=D_BOSS / 2,
                       height=L_BOSS, resolution=64)
    shaft = pv.Cylinder(center=(-L_BOSS - L_SHAFT / 2, 0, 0), direction=(1, 0, 0),
                        radius=D_SHAFT / 2, height=L_SHAFT, resolution=32)
    edges = [m.extract_feature_edges(feature_angle=30, boundary_edges=True, manifold_edges=False,
                                     non_manifold_edges=False) for m in (body, boss, shaft)]
    return pv.merge(edges)


if __name__ == "__main__":
    m = build_motor_mesh()
    print("geometry from:", GEOMETRY_SOURCE)
    print(m)
    for pid, name in PART_NAMES.items():
        print(f"  {name:12s} cells {(m.cell_data['part'] == pid).sum():6d}")
    print("bounds:", np.round(m.bounds, 2))
