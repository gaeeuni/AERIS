"""
Extended Icepak data campaign for the 17HS4023 cooling twin (one AEDT session, resumable).

Usage:  python sweep_ext.py --dry-run                         # print the plan, no AEDT
        python sweep_ext.py                                   # all campaigns, fields on
        python sweep_ext.py --campaigns speed power --cores 4
        python sweep_ext.py --campaigns base --extract-only   # only export fields of solved designs

Campaigns (run in this order inside ONE AEDT session - the student license allows one Icepak):
  speed      dense v_fan sweep on the existing design Motor_v2_Fan (cross-flow, -Y inlet)
             -> results/sweep_ext_speed.csv
  power      power-linearity check, new design Motor_v2_FanPower (= Motor_v2_Fan geometry,
             Winding_Heat "Total Power" driven by design variable p_heat), P x v grid
             -> results/sweep_ext_power.csv (R_ca per case). The v=0 cases run with the
             same ZeroEquation turbulence setup and a zero-velocity -Y inlet (= wall), so
             they are NOT the Motor_v2 natural-convection reference (laminar, all faces
             open): gain is written as NaN with a note; use them only for the 2 W vs 6 W
             comparison inside this design. A true natural-convection linearity check needs a
             p_heat sweep on a laminar/all-opening Motor_v2 variant (not done here).
  transient  fan-on heat-up, new transient design Motor_v2_FanHeatUp at v = 2 m/s, 0..1800 s
             -> results/heatup_Motor_v2_FanHeatUp.csv + _fit.json (tau with fan)
  axial      airflow-direction variant, new design Motor_v2_FanAxial, inlet on the -X region
             face blowing +X along the motor axis -> results/sweep_ext_axial.csv
  base       field export only for the already solved natural-convection designs
             Motor_v2 (steady) and Motor_v2_HeatUp (transient)
Field export (unless --no-fields): every solved condition is sampled on ONE fixed point set
(2 mm grid clipped to the motor solids + surface points, see motor_points()) and written to
results/fields/<tag>.csv (x_mm,y_mm,z_mm,T_C) + <tag>.json - the shared data contract with the
viewer / model/build_alpha_beta.py.

Resume: a condition is skipped when its row is already in the campaign CSV with solve_ok
True (and, with fields on, its field CSV exists). A row with solve_ok False is re-solved on
the next run (fields of a failed solve are never exported; they are overwritten on retry).
Before solving, the monitors are read for that exact variation; if AEDT already holds the
solution, no solve is started.
Never run this while another Icepak session (e.g. fan_sweep.py) is open.

PyAEDT 1.9.0 calls used here were checked against the installed source (see the report /
comments marked "API:").
"""
import argparse
import csv
import json
import math
import re
import shutil
import time
from pathlib import Path

import numpy as np

# Constants and helpers of the existing model (importing does not start AEDT).
from build_motor_model import (CORE_X0, CORE_X1, D_BOSS, D_SHAFT, L_BODY, L_BOSS, L_FRONT,
                               L_SHAFT, L_STATOR, MONITORS, PROJECT, RESULTS, W, WORK,
                               WORK_RESULTS, add_steady_setup, build)

FIELDS = RESULTS / "fields"                 # contract location (non-ASCII path, Python only)
WORK_FIELDS = WORK_RESULTS / "fields"       # AEDT writes .fld files here (ASCII path)
P_NOM = 3.92                                # heat load of all existing v2 designs [W]
STEADY_SOL = "Steady : SteadyState"
TR_SETUP = "HeatUp"
TR_SOL = f"{TR_SETUP} : Transient"
AEDT_KW = dict(version="2025.2", student_version=True, non_graphical=False, close_on_exit=False)

D_FAN = "Motor_v2_Fan"
D_POWER = "Motor_v2_FanPower"
D_FAN_TR = "Motor_v2_FanHeatUp"
D_AXIAL = "Motor_v2_FanAxial"
D_NAT = "Motor_v2"
D_NAT_TR = "Motor_v2_HeatUp"

R_CA_NAT = (57.587 - 22.005) / 3.92        # v2 steady natural convection (as in fan_sweep.py)


# ----------------------------------------------------------------------------------------
# fixed sample point set (shared with model/build_alpha_beta.py --synthetic, keep in sync)
# ----------------------------------------------------------------------------------------
def _centered(lo, hi, step):
    """Grid points symmetric about the centre of [lo, hi], strictly inside the interval."""
    n = int(math.floor((hi - lo) / step))
    c = (lo + hi) / 2
    return c + (np.arange(n) - (n - 1) / 2) * step


def motor_points(step=2.0, inset=0.3):
    """Return (points (N,3) in mm, part labels (N,)) - deterministic, identical for every tag.
    Interior: grid clipped to body box, front boss and shaft. Surface: points `inset` mm
    inside every exposed face (a point exactly on a face is ambiguous for the calculator)."""
    h = W / 2
    pts, part = [], []

    def add(arr, label):
        arr = np.asarray(arr, float).reshape(-1, 3)
        pts.append(arr)
        part.extend([label] * len(arr))

    # virtual sensors first (index 0 = winding monitor, 1 = case NTC spot)
    add([MONITORS["T_winding"], MONITORS["T_case"]], "monitor")
    ys = _centered(-h, h, step)
    xs = _centered(0.0, L_BODY, step)
    X, Y, Z = np.meshgrid(xs, ys, ys, indexing="ij")
    add(np.c_[X.ravel(), Y.ravel(), Z.ravel()], "body")
    # front boss (X -2..0, D22) and shaft (X -26..-2, D5)
    xb = _centered(-L_BOSS, 0.0, step) if L_BOSS >= step else np.array([-L_BOSS / 2])
    Yb, Zb = np.meshgrid(ys, ys, indexing="ij")
    rb = np.hypot(Yb, Zb).ravel()
    keep = rb <= D_BOSS / 2 - inset
    for x in xb:
        add(np.c_[np.full(keep.sum(), x), Yb.ravel()[keep], Zb.ravel()[keep]], "boss")
    xsft = _centered(-L_BOSS - L_SHAFT, -L_BOSS, step)
    ring = np.array([[0, 0], [2, 0], [-2, 0], [0, 2], [0, -2]], float)
    ring = ring[np.hypot(ring[:, 0], ring[:, 1]) <= D_SHAFT / 2 - inset]
    for x in xsft:
        add(np.c_[np.full(len(ring), x), ring], "shaft")
    # body surfaces
    Ya, Za = np.meshgrid(ys, ys, indexing="ij")
    for x in (inset, L_BODY - inset):                          # front / rear faces
        add(np.c_[np.full(Ya.size, x), Ya.ravel(), Za.ravel()], "surf_body")
    Xa, Sa = np.meshgrid(xs, ys, indexing="ij")
    for s in (-1, 1):
        add(np.c_[Xa.ravel(), np.full(Xa.size, s * (h - inset)), Sa.ravel()], "surf_body")   # +-Y
        add(np.c_[Xa.ravel(), Sa.ravel(), np.full(Xa.size, s * (h - inset))], "surf_body")   # +-Z
    # boss front face + boss rim, shaft tip
    add(np.c_[np.full(keep.sum(), -L_BOSS + inset), Yb.ravel()[keep], Zb.ravel()[keep]], "surf_boss")
    ang = np.deg2rad(np.arange(0, 360, 15))
    rr = D_BOSS / 2 - inset
    add(np.c_[np.full(ang.size, -L_BOSS / 2), rr * np.cos(ang), rr * np.sin(ang)], "surf_boss")
    add(np.c_[np.full(len(ring), -L_BOSS - L_SHAFT + inset), ring], "surf_shaft")
    allp = np.round(np.vstack(pts), 4)
    _, first = np.unique(allp, axis=0, return_index=True)            # drop duplicates, keep order
    first = np.sort(first)
    return allp[first], np.array(part)[first]


# ----------------------------------------------------------------------------------------
# small utilities
# ----------------------------------------------------------------------------------------
def vstr(v):
    """Velocity string exactly as fan_sweep.py formats it (so solved variations match)."""
    return f"{float(v)}m_per_sec"


def pstr(p):
    return f"{float(p)}W"


def tag_of(design, v, p, t=None):
    f = lambda x: f"{x:g}".replace(".", "p")
    tag = f"{design}_v{f(v)}_P{f(p)}"
    return tag if t is None else f"{tag}_t{int(round(t))}"


def read_rows(path):
    if not path.exists():
        return []
    with open(path, encoding="utf-8") as f:
        return list(csv.DictReader(f))


def write_rows(path, rows):
    if not rows:
        return
    keys = list(rows[0])
    for r in rows[1:]:
        keys += [k for k in r if k not in keys]
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def upsert(rows, row, keys):
    """Replace the row with the same key fields (compared as floats) or append."""
    def same(a):
        return all(math.isclose(float(a[k]), float(row[k]), abs_tol=1e-9) for k in keys)
    rows[:] = [r for r in rows if not same(r)] + [row]
    rows.sort(key=lambda r: tuple(float(r[k]) for k in keys))


def row_failed(r):
    """True if a CSV row records a failed solve (solve_ok False/0) - such rows are dropped by
    model/fit_fan.py, so they must not count as 'done' here either."""
    return str(r.get("solve_ok", "True")).strip().lower() in ("false", "0")


def has_row(rows, ok_only=False, **kv):
    """True if a row matches all key fields (as floats); ok_only ignores failed-solve rows."""
    return any(all(math.isclose(float(r[k]), float(v), abs_tol=1e-9) for k, v in kv.items())
               and not (ok_only and row_failed(r))
               for r in rows)


def field_done(tag):
    return (FIELDS / f"{tag}.csv").exists() and (FIELDS / f"{tag}.json").exists()


# ----------------------------------------------------------------------------------------
# AEDT helpers (all PyAEDT calls are here)
# ----------------------------------------------------------------------------------------
def goto_design(ipk, name, solution_type=None):
    """Activate (or create) a design in the SAME desktop.
    Existing design -> Design.set_active_design (application/design.py:4689), which re-inits
    with solution_type=None. (insert_design would pass the CURRENT design's solution type and
    the odesign setter (design.py:1516 ff.) would then overwrite the solution type of the
    existing design - e.g. turn Motor_v2 transient.)
    New design -> Design.insert_design(name, solution_type) (design.py:4151) -> _init_design
    (design.py:369) re-runs Icepak.__init__ with new_desktop=False in the same desktop."""
    if ipk.design_name == name:
        return ipk
    if name in ipk.design_list:                                       # API: design.py:920
        ipk.set_active_design(name)
    else:
        if solution_type is None:
            raise SystemExit(f"design {name} does not exist")
        ipk.insert_design(name=name, solution_type=solution_type)
    if ipk.design_name != name:
        raise RuntimeError(f"active design is {ipk.design_name}, expected {name}")
    return ipk


def is_empty(ipk):
    return not (set(ipk.modeler.object_names) - {"Region"})


def var_dict(ipk, v=None, p=None):
    """design_variation_dict for monitor.value: only variables that exist in this design."""
    have = ipk.variable_manager.variables
    d = {}
    if v is not None and "v_fan" in have:
        d["v_fan"] = [vstr(v)]
    if p is not None and "p_heat" in have:
        d["p_heat"] = [pstr(p)]
    return d


def read_monitors(ipk, setup_sol, dvd):
    """{name: (times or None, [values])} for ONE variation.
    API: ObjectMonitor.value(quantity, setup, design_variation_dict, si_out)
    (visualization/post/monitor_icepak.py:908) - without design_variation_dict it returns ALL
    solved variations, so dvd must name every swept variable of the design."""
    out = {}
    for name, mon in ipk.monitor.all_monitors.items():      # API: monitor_icepak.py:289
        res = mon.value(quantity="Temperature", setup=setup_sol, si_out=False,
                        design_variation_dict=dvd or None)
        if not res:
            raise RuntimeError(f"{name}: no data for {dvd}")
        if len(res) != 1:
            raise RuntimeError(f"{name}: expected one variation for {dvd}, got {len(res)}")
        entry = next(iter(res.values()))
        vals = [float(x) for x in entry["Temperature"]["Value"]]
        times = None
        var = entry.get("Variation", {})
        for key in ("Time", "time"):
            if key in var:
                raw = list(var[key])
                unit = raw[-1] if raw and isinstance(raw[-1], str) else "s"
                nums = [float(x) for x in raw if not isinstance(x, str)]
                scale = {"s": 1.0, "ms": 1e-3, "min": 60.0, "h": 3600.0}.get(unit, 1.0)
                times = [t * scale for t in nums]
        if not vals:
            raise RuntimeError(f"{name}: empty result for {dvd}")
        out[name] = (times, vals)
    return out


def _num(s):
    m = re.match(r"\s*([-+0-9.eE]+)", str(s))
    return float(m.group(1)) if m else None


def is_solved(ipk, setup_sol, dvd):
    """True/False whether this variation has a solution, None if AEDT cannot tell.
    Asking the monitor of an UNSOLVED variation ("no trace data") leaves the AEDT gRPC session
    broken (the next analyze/Save fail), so check Solutions.ListVariations first."""
    try:
        lst = [str(s) for s in ipk.odesign.GetModule("Solutions").ListVariations(setup_sol)]
    except Exception:
        return None
    if not dvd:
        return bool(lst)
    for s in lst:
        pairs = dict(re.findall(r"(\w+)='([^']*)'", s))
        if all(k in pairs and _num(pairs[k]) is not None and
               math.isclose(_num(pairs[k]), _num(v[0]), rel_tol=1e-6, abs_tol=1e-9)
               for k, v in dvd.items()):
            return True
    return False


def steady_temps(ipk, dvd):
    """Monitor temperatures if this variation is solved, else None (no exception)."""
    try:
        res = read_monitors(ipk, STEADY_SOL, dvd)
        return {k: v[1][-1] for k, v in res.items()}
    except Exception as e:                                           # not solved yet
        print(f"   (no solution for {dvd}: {str(e)[:80]})")
        return None


def set_vars(ipk, v=None, p=None):
    """API: Design.__setitem__ (application/design.py:346) -> variable_manager."""
    if v is not None:
        ipk["v_fan"] = vstr(v)
    if p is not None and "p_heat" in ipk.variable_manager.variables:
        ipk["p_heat"] = pstr(p)


def solve(ipk, setup, cores):
    """API: Analysis.analyze(setup, cores) (application/analysis.py:1752), solves the nominal
    variation = current variable values. Returns (ok, minutes)."""
    t0 = time.time()
    ok = ipk.analyze(setup=setup, cores=cores)
    ipk.save_project()                                               # API: design.py:4553
    return bool(ok), round((time.time() - t0) / 60, 1)


def make_turbulent(setup):
    """Same flow model as fan_sweep.py (zero-equation turbulence for forced flow)."""
    for k, val in (("Flow Regime", "Turbulent"), ("Turbulent Model Eqn", "ZeroEquation")):
        if k in setup.props:
            setup.props[k] = val
    setup.update()


def build_fan_design(ipk, inlet="-Y", power_var=False):
    """Build the v2 motor + fan inlet in the (empty) active design.
    inlet "-Y": exactly build(..., fan_inlet="v_fan") as Motor_v2_Fan.
    inlet "-X": build without inlet (all faces = one opening boundary), then delete that
    opening and re-assign: openings on 5 faces + velocity inlet (v_fan, 0, 0) on the -X face.
    power_var: drive Winding_Heat "Total Power" with design variable p_heat."""
    ipk["v_fan"] = vstr(1.0)
    if power_var:
        ipk["p_heat"] = pstr(P_NOM)
    if inlet == "-Y":
        build(ipk, P_NOM, v2=True, mesh_res=4, fan_inlet="v_fan")
    elif inlet == "-X":
        build(ipk, P_NOM, v2=True, mesh_res=4, fan_inlet=None)
        # API: Design.boundaries (design.py:453), BoundaryObject.type (boundary/common.py:357),
        #      BoundaryCommon.delete -> oboundary.DeleteBoundaries (boundary/common.py:136)
        for b in list(ipk.boundaries):
            if b.type == "Opening":
                b.delete()
        region = ipk.modeler["Region"]
        inl = min(region.faces, key=lambda f: f.center[0])           # the -X face
        # API: Icepak.assign_openings (icepak.py:329), assign_velocity_free_opening (icepak.py:4227)
        ipk.assign_openings([f.id for f in region.faces if f.id != inl.id])
        ipk.assign_velocity_free_opening(inl.id, boundary_name="Fan_Inlet",
                                         velocity=["v_fan", "0m_per_sec", "0m_per_sec"])
    else:
        raise ValueError(inlet)
    if power_var:
        # assign_solid_block stores the power as props["Total Power"] (icepak.py:3703 ff.);
        # BoundaryProps.__setitem__ (boundary/common.py:48) auto-calls BoundaryObject.update
        # -> oboundary.EditBlockBoundary for type "Block" (boundary/common.py:635 ff.)
        blk = next(b for b in ipk.boundaries if b.name == "Winding_Heat")
        blk.props["Total Power"] = "p_heat"
        print("   Winding_Heat Total Power ->", blk.props["Total Power"])


def read_fld(path, pts_mm, t_amb_hint):
    """Parse an AEDT ExportToFile result -> T_C (N,). Rows are numeric 'x y z value';
    header/unit lines are skipped. Coordinates are normalised to mm (metres detected by
    max|xyz| < 0.5); points are matched by order only when the count agrees and every
    coordinate is within 0.05 mm of the sample set, else by nearest neighbour (KD-tree). Kelvin output is detected (median > 150) and converted."""
    rows = []
    for line in Path(path).read_text(errors="replace").splitlines():
        parts = line.replace(",", " ").split()
        if len(parts) < 4:
            continue
        try:
            xyz = [float(s) for s in parts[:3]]
        except ValueError:
            continue
        try:
            val = float(parts[-1])
        except ValueError:
            val = float("nan")
        rows.append(xyz + [val])
    if not rows:
        raise RuntimeError(f"no numeric rows in {path}")
    a = np.array(rows)
    T = a[:, 3]
    xyz = a[:, :3]
    if np.nanmax(np.abs(xyz)) < 0.5:                                 # file in metres -> mm
        xyz = xyz * 1000.0
    pts_mm = np.asarray(pts_mm, dtype=float)
    # Order matching only when the count agrees AND every coordinate agrees (< 0.05 mm);
    # otherwise (other order / units / dropped points) fall back to nearest-neighbour matching.
    if len(a) == len(pts_mm) and np.all(np.isfinite(xyz)) \
            and float(np.max(np.abs(xyz - pts_mm))) < 0.05:
        T_out = T
    else:
        if len(a) == len(pts_mm):
            print("   point order/coordinates differ from the sample set -> matching by position")
        from scipy.spatial import cKDTree
        d, idx = cKDTree(xyz).query(pts_mm)
        T_out = np.where(d < 0.05, T[idx], np.nan)
        print(f"   matched {np.isfinite(T_out).sum()}/{len(pts_mm)} points by position")
    if np.nanmedian(T_out) > 150.0 and t_amb_hint < 150.0:
        T_out = T_out - 273.15
    return T_out


def export_fields(ipk, tag, meta, pts, setup_sol, variations, time_s=None, force=False):
    """Sample 'Temp' on the fixed point set -> fields/<tag>.csv + .json.
    API: PostProcessor3D.export_field_file(quantity, solution, variations, output_file,
    intrinsics, sample_points_file, export_with_sample_points, export_in_si_system)
    (visualization/post/post_common_3d.py:758) -> oFieldsReporter.ExportToFile.
    variations values are passed to AEDT verbatim ('2.0m_per_sec'); intrinsics {} for steady
    (no intrinsic), {"Time": "600s"} for transient (_check_intrinsics, post_common_3d.py:232).
    force: overwrite an existing tag (e.g. fields left over from a previously failed solve)."""
    if field_done(tag) and not force:
        print("   fields exist:", tag)
        return
    WORK_FIELDS.mkdir(parents=True, exist_ok=True)
    FIELDS.mkdir(parents=True, exist_ok=True)
    pts_file = WORK_FIELDS / "motor_points.pts"
    if not pts_file.exists():
        # Unit header as PyAEDT writes it for sample_points (post_common_3d.py:925 ff.)
        with open(pts_file, "w", encoding="ascii") as f:
            f.write("Unit=mm\n")
            for p in pts:
                f.write(f"{p[0]} {p[1]} {p[2]}\n")
    out = WORK_FIELDS / f"{tag}.fld"
    if out.exists():
        out.unlink()                              # never parse a stale .fld of an earlier run
    intr = {} if time_s is None else {"Time": f"{time_s:g}s"}
    res = ipk.post.export_field_file(quantity="Temp", solution=setup_sol, variations=variations,
                                     output_file=str(out), intrinsics=intr,
                                     sample_points_file=str(pts_file),
                                     export_with_sample_points=True,
                                     export_in_si_system=False)       # points are in mm
    if not res or not out.exists():
        print("   !! field export failed:", tag)
        return
    T = read_fld(out, pts, meta["T_ambient"])
    with open(FIELDS / f"{tag}.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["x_mm", "y_mm", "z_mm", "T_C"])
        for p, t in zip(pts, T):
            w.writerow([f"{p[0]:g}", f"{p[1]:g}", f"{p[2]:g}", "nan" if not np.isfinite(t) else f"{t:.4f}"])
    meta = dict(meta, tag=tag, field_T_winding_pt=float(T[0]), field_T_case_pt=float(T[1]))
    (FIELDS / f"{tag}.json").write_text(json.dumps(meta, indent=1), encoding="utf-8")
    print(f"   fields -> {tag}.csv  (T at winding pt {T[0]:.2f} vs monitor {meta['T_winding']:.2f})")


V0_NOTE = ("v=0 in a fan design: ZeroEquation turbulence + zero-velocity inlet face (= wall); "
           "NOT comparable with Motor_v2 natural convection (laminar, all faces open) - "
           "compare only within the same design (e.g. 2 W vs 6 W)")


def steady_row(T, v, p, solve_min=None, ok=True):
    """gain = R_CA_NAT / R_ca only for v > 0 (forced flow, same flow model as fan_sweep.py);
    for v = 0 the fan designs are not the natural-convection reference -> gain NaN + note."""
    r_ca = (T["T_case"] - T["T_ambient"]) / p
    v0 = math.isclose(float(v), 0.0, abs_tol=1e-12)
    return {"v_mps": v, "P_W": p, "solve_ok": ok, "solve_min": solve_min,
            "T_winding": round(T["T_winding"], 3), "T_case": round(T["T_case"], 3),
            "T_ambient": round(T["T_ambient"], 3), "R_ca_K_per_W": round(r_ca, 4),
            "R_wc_K_per_W": round((T["T_winding"] - T["T_case"]) / p, 4),
            "gain": float("nan") if v0 else round(R_CA_NAT / r_ca, 4),
            "note": V0_NOTE if v0 else ""}


def steady_cases(ipk, design, cases, csv_path, args, pts, inlet_label):
    """Generic resumable steady loop over [(v, p)] in the active design."""
    rows = read_rows(csv_path)
    for v, p in cases:
        tag = tag_of(design, v, p)
        # A row with solve_ok=False is NOT done: it is re-solved (fit_fan.py drops such rows,
        # so skipping it would lose that speed for good).
        retry = has_row(rows, v_mps=v, P_W=p) and not has_row(rows, ok_only=True, v_mps=v, P_W=p)
        need_fields = not args.no_fields and (retry or not field_done(tag))
        if not retry and has_row(rows, v_mps=v, P_W=p) and not need_fields:
            print(f"  skip {tag} (done)")
            continue
        dvd = var_dict(ipk, v, p)
        # On retry the stored (failed) solution would be read back -> force a new solve.
        # Only read back a variation we KNOW is solved (CSV row, or --extract-only): querying an
        # unsolved variation's monitor breaks the AEDT gRPC session (next analyze/Save fail).
        known = has_row(rows, ok_only=True, v_mps=v, P_W=p) or args.extract_only or args.trust_solved
        T = None if (retry or not known) else steady_temps(ipk, dvd)
        solve_min, ok = None, True
        if T is None:
            if args.extract_only:
                print(f"  {tag}: {'previous solve failed' if retry else 'not solved'}, "
                      f"--extract-only -> skip")
                continue
            set_vars(ipk, v, p)
            print(f"  {'re-solving' if retry else 'solving'} {tag} ...", flush=True)
            ok, solve_min = solve(ipk, "Steady", args.cores)
            T = steady_temps(ipk, dvd)
            if T is None:
                print(f"  !! {tag}: still no result after solve (ok={ok})")
                continue
        row = dict(steady_row(T, v, p, solve_min, ok), design=design, inlet=inlet_label)
        upsert(rows, row, ["v_mps", "P_W"])
        write_rows(csv_path, rows)
        print("  ", row, flush=True)
        if not ok:
            # row kept as solve_ok=False (retried next run); no fields from a failed solve
            print(f"  !! {tag}: analyze() reported failure -> no field export, retry next run")
            continue
        if need_fields:
            fvars = {k: val[0] for k, val in dvd.items()}
            meta = {"design": design, "setup": STEADY_SOL, "v_mps": v, "power_W": p,
                    "T_winding": T["T_winding"], "T_case": T["T_case"],
                    "T_ambient": T["T_ambient"], "inlet": inlet_label}
            if row["note"]:
                meta["note"] = row["note"]
            export_fields(ipk, tag, meta, pts, STEADY_SOL, fvars, force=retry)
    return rows


def transient_fit(times, tw, tc, ta, p):
    from scipy.optimize import curve_fit
    t = np.asarray(times)
    rise = np.asarray(tc) - ta[0]
    model = lambda tt, dinf, tau: dinf * (1 - np.exp(-tt / tau))
    (dinf, tau), _ = curve_fit(model, t, rise, p0=(max(rise[-1], 1e-3) * 1.05, 300.0))
    rmse = float(np.sqrt(np.mean((model(t, dinf, tau) - rise) ** 2)))
    return {"power_W": p, "dT_case_inf_K": round(dinf, 3), "tau_s": round(tau, 1),
            "tau_min": round(tau / 60, 2), "R_ca_K_per_W": round(dinf / p, 3),
            "C_J_per_K": round(tau / (dinf / p), 1),
            "R_wc_K_per_W_end": round((tw[-1] - tc[-1]) / p, 3), "fit_rmse_K": round(rmse, 3)}


def transient_fields(ipk, design, v, p, series, times_wanted, pts, args):
    if args.no_fields:
        return
    t_all = np.asarray(series["T_case"][0])
    for t in times_wanted:
        if t > t_all[-1] + 1e-6:
            continue
        tag = tag_of(design, v, p, t)
        meta = {"design": design, "setup": TR_SOL, "v_mps": v, "power_W": p, "time_s": t,
                **{k: float(np.interp(t, series[k][0], series[k][1]))
                   for k in ("T_winding", "T_case", "T_ambient")}}
        fvars = {k: val[0] for k, val in var_dict(ipk, v if v else None).items()}
        export_fields(ipk, tag, meta, pts, TR_SOL, fvars or None, time_s=t)


def write_series(design, series, fit):
    names = ["T_winding", "T_case", "T_ambient"]
    times = series["T_case"][0]
    with open(RESULTS / f"heatup_{design}.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["time_s"] + names)
        for i, t in enumerate(times):
            w.writerow([t] + [series[n][1][i] for n in names])
    (RESULTS / f"heatup_{design}_fit.json").write_text(json.dumps(fit, indent=2), encoding="utf-8")


# ----------------------------------------------------------------------------------------
# campaigns
# ----------------------------------------------------------------------------------------
def run_speed(ipk, args, pts):
    goto_design(ipk, D_FAN)
    if is_empty(ipk):
        raise SystemExit(f"{D_FAN} has no geometry - run fan_sweep.py first")
    speeds = sorted(set(args.speeds) | (set(args.field_speeds) if not args.no_fields else set()))
    # already-solved fan_sweep speeds are only extracted (steady_temps finds them)
    steady_cases(ipk, D_FAN, [(v, P_NOM) for v in speeds], RESULTS / "sweep_ext_speed.csv",
                 args, pts, "-Y cross-flow")


def run_power(ipk, args, pts):
    goto_design(ipk, D_POWER, "SteadyState")
    if is_empty(ipk):
        print(f"  building {D_POWER}")
        build_fan_design(ipk, "-Y", power_var=True)
        make_turbulent(add_steady_setup(ipk, radiation=True))
        ipk.save_project()
    cases = [(v, p) for v in args.power_speeds for p in args.powers]
    rows = steady_cases(ipk, D_POWER, cases, RESULTS / "sweep_ext_power.csv", args, pts,
                        "-Y cross-flow")
    for v in args.power_speeds:
        r = {float(x["P_W"]): float(x["R_ca_K_per_W"]) for x in rows
             if math.isclose(float(x["v_mps"]), v)}
        if len(r) >= 2:
            lo, hi = min(r), max(r)
            print(f"  linearity v={v}: R_ca({lo}W)={r[lo]:.3f}  R_ca({hi}W)={r[hi]:.3f}  "
                  f"ratio={r[hi] / r[lo]:.3f}")


def run_transient(ipk, args, pts):
    goto_design(ipk, D_FAN_TR, "Transient")
    v, p = args.tr_speed, P_NOM
    if is_empty(ipk):
        print(f"  building {D_FAN_TR}")
        build_fan_design(ipk, "-Y")
        ipk["v_fan"] = vstr(v)
        # API: Icepak.create_setup(name, setup_type) (icepak.py:3393); "IcepakTransient" as in
        # transient_heatup.py (setup_templates.py:2350)
        setup = ipk.create_setup(TR_SETUP, setup_type="IcepakTransient")
        props = {"Include Gravity": True, "Flow Regime": "Turbulent",
                 "Turbulent Model Eqn": "ZeroEquation",
                 "Radiation Model": "Discrete Ordinates Model",
                 "Start Time": "0s", "Stop Time": f"{args.tr_stop:g}s",
                 "Time Step": f"{args.tr_dt:g}s", "Iterations per Time Step": 20,
                 "SaveFieldsType": "Every N Steps", "N Steps": str(args.tr_save_every)}
        for k, val in props.items():
            setup.props[k] = val
        setup.update()
        ipk.save_project()
    dvd = var_dict(ipk, v)
    series, done = None, False
    if (RESULTS / f"heatup_{D_FAN_TR}.csv").exists() or args.extract_only:   # never query unsolved
        try:
            series = read_monitors(ipk, TR_SOL, dvd)
            done = series["T_case"][0] and series["T_case"][0][-1] >= args.tr_stop - 1e-6
        except Exception:
            series, done = None, False
    if not done:
        if args.extract_only:
            print("  transient not solved, --extract-only -> skip")
            return
        set_vars(ipk, v)
        print(f"  solving {D_FAN_TR} 0..{args.tr_stop:g}s ...", flush=True)
        ok, mins = solve(ipk, TR_SETUP, args.cores)
        print(f"  analyze ok={ok}  {mins} min")
        series = read_monitors(ipk, TR_SOL, dvd)
    s = {k: series[k] for k in ("T_winding", "T_case", "T_ambient")}
    fit = transient_fit(s["T_case"][0], s["T_winding"][1], s["T_case"][1], s["T_ambient"][1], p)
    fit.update(design=D_FAN_TR, v_mps=v, tau_nat_s=1062.5,
               R_ca_ss_from_speed_sweep="compare with sweep_ext_speed.csv / fan_sweep.csv")
    write_series(D_FAN_TR, s, fit)
    print("  fan-on heat-up fit:", fit)
    transient_fields(ipk, D_FAN_TR, v, p, s, args.tr_field_times, pts, args)


def run_axial(ipk, args, pts):
    goto_design(ipk, D_AXIAL, "SteadyState")
    if is_empty(ipk):
        print(f"  building {D_AXIAL}")
        build_fan_design(ipk, "-X")
        make_turbulent(add_steady_setup(ipk, radiation=True))
        ipk.save_project()
    steady_cases(ipk, D_AXIAL, [(v, P_NOM) for v in args.axial_speeds],
                 RESULTS / "sweep_ext_axial.csv", args, pts, "-X axial")


def run_base(ipk, args, pts):
    if args.no_fields:
        return
    goto_design(ipk, D_NAT)
    T = steady_temps(ipk, {})
    if T:
        meta = {"design": D_NAT, "setup": STEADY_SOL, "v_mps": 0.0, "power_W": P_NOM, **T,
                "inlet": "none (natural convection)"}
        export_fields(ipk, tag_of(D_NAT, 0, P_NOM), meta, pts, STEADY_SOL, None)
    goto_design(ipk, D_NAT_TR)
    try:
        series = read_monitors(ipk, TR_SOL, {})
    except Exception as e:
        print("  no transient result in", D_NAT_TR, e)
        return
    transient_fields(ipk, D_NAT_TR, 0.0, P_NOM, series, args.nat_field_times, pts, args)


CAMPAIGNS = {"speed": run_speed, "power": run_power, "transient": run_transient,
             "axial": run_axial, "base": run_base}


def plan(args, pts):
    n_fields = 0
    print("=== sweep_ext plan ===")
    print("project :", PROJECT)
    print("results :", RESULTS, "| fields:", "OFF" if args.no_fields else FIELDS)
    print(f"points  : {len(pts)} fixed sample points (written to fields/points.csv)")
    est = 0.0
    for c in args.campaigns:
        if c == "speed":
            sp = sorted(set(args.speeds) | (set() if args.no_fields else set(args.field_speeds)))
            new = [v for v in sp if v in args.speeds]
            print(f"[speed]     {D_FAN}: v_fan = {sp} (solve {new}; others already solved by "
                  f"fan_sweep -> extract only)")
            est += 3.8 * len(new)
            n_fields += len(sp)
        elif c == "power":
            cases = [(v, p) for v in args.power_speeds for p in args.powers]
            print(f"[power]     {D_POWER} (new, p_heat variable): (v,P) = {cases}")
            est += 3 + 3.8 * len(cases)
            n_fields += len(cases)
        elif c == "transient":
            nst = int(args.tr_stop / args.tr_dt)
            print(f"[transient] {D_FAN_TR} (new): v = {args.tr_speed} m/s, 0..{args.tr_stop:g} s, "
                  f"dt {args.tr_dt:g} s ({nst} steps), fields every {args.tr_save_every} steps, "
                  f"export t = {args.tr_field_times}")
            est += 3 + nst * 0.25
            n_fields += len(args.tr_field_times)
        elif c == "axial":
            print(f"[axial]     {D_AXIAL} (new, -X inlet): v = {args.axial_speeds}")
            est += 3 + 3.8 * len(args.axial_speeds)
            n_fields += len(args.axial_speeds)
        elif c == "base":
            print(f"[base]      fields of solved {D_NAT} (steady) and {D_NAT_TR} at t = "
                  f"{args.nat_field_times}")
            n_fields += 1 + len(args.nat_field_times)
    if not args.no_fields:
        est += 0.5 * n_fields
        print(f"field tags: ~{n_fields}")
    print(f"estimated wall time: ~{est:.0f} min (steady ~3.8 min/variation as in fan_sweep, "
          f"transient ~0.25 min/step, field export ~0.5 min/tag) - rough")
    print("NOTE: run only when no other Icepak session (fan_sweep.py) is open.")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--campaigns", nargs="+", default=list(CAMPAIGNS), choices=list(CAMPAIGNS))
    ap.add_argument("--speeds", type=float, nargs="+", default=[0.25, 0.75, 1.5, 2.5, 5.0])
    ap.add_argument("--field-speeds", type=float, nargs="*", default=[0.5, 1.0, 2.0, 3.5],
                    help="already solved Motor_v2_Fan speeds to extract fields from")
    ap.add_argument("--powers", type=float, nargs="+", default=[2.0, 6.0])
    ap.add_argument("--power-speeds", type=float, nargs="+", default=[0.0, 2.0])
    ap.add_argument("--tr-speed", type=float, default=2.0)
    ap.add_argument("--tr-stop", type=float, default=1800.0)
    ap.add_argument("--tr-dt", type=float, default=10.0)
    ap.add_argument("--tr-save-every", type=int, default=6, help="save fields every N steps")
    ap.add_argument("--tr-field-times", type=float, nargs="+", default=[60, 180, 300, 600, 1200, 1800])
    ap.add_argument("--nat-field-times", type=float, nargs="+", default=[300, 600, 1200, 1800, 3600])
    ap.add_argument("--axial-speeds", type=float, nargs="+", default=[1.0, 2.0])
    ap.add_argument("--cores", type=int, default=4)
    ap.add_argument("--no-fields", action="store_true")
    ap.add_argument("--extract-only", action="store_true", help="never start a solve")
    ap.add_argument("--trust-solved", action="store_true",
                    help="read back variations without a CSV row (only if you know they are solved)")
    ap.add_argument("--dry-run", action="store_true", help="print the plan, do not start AEDT")
    args = ap.parse_args()

    pts, part = motor_points()
    plan(args, pts)
    if args.dry_run:
        return
    RESULTS.mkdir(exist_ok=True)
    FIELDS.mkdir(parents=True, exist_ok=True)
    with open(FIELDS / "points.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["x_mm", "y_mm", "z_mm", "part"])
        for p, lab in zip(pts, part):
            w.writerow([f"{p[0]:g}", f"{p[1]:g}", f"{p[2]:g}", lab])

    from ansys.aedt.core import Icepak
    WORK.mkdir(parents=True, exist_ok=True)
    WORK_RESULTS.mkdir(exist_ok=True)
    # API: Icepak.__init__(project, design, solution_type, version, non_graphical, new_desktop,
    #      close_on_exit, student_version) (icepak.py:173)
    ipk = Icepak(project=str(PROJECT), design=D_FAN, new_desktop=True, **AEDT_KW)
    try:
        for c in args.campaigns:
            print(f"\n=== campaign {c} ===", flush=True)
            try:
                CAMPAIGNS[c](ipk, args, pts)
            except SystemExit as e:
                print("  campaign stopped:", e)
            except Exception as e:                                   # keep the session for the rest
                print(f"  !! campaign {c} failed: {type(e).__name__}: {e}")
            ipk.save_project()
    finally:
        # API: Design.release_desktop (design.py:3114) - frees the single student license
        ipk.release_desktop(close_projects=True, close_desktop=True)
        for f in WORK_RESULTS.glob("sweep_ext_*"):
            shutil.copy(f, RESULTS / f.name)


if __name__ == "__main__":
    main()
