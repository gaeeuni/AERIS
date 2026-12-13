"""
Phase 2 - fan (forced cross-flow) sweep of the 17HS4023 Icepak model.

Same v2 geometry/materials as the natural-convection model (build_motor_model.build, mesh res 4),
but the -Y face of the air region is a velocity inlet blowing +Y across the motor body
(the DC-motor propeller fan beside the rig). One design, design variable v_fan, one steady
solve per speed. Gives R_ca(v) = (T_case - T_amb) / P and the twin's fan gain
    gain(v) = R_ca(natural convection) / R_ca(v)

Run:  python fan_sweep.py                 # build (if needed) + solve all speeds
      python fan_sweep.py --speeds 0.5 1 2 3.5
Output: results/fan_sweep.csv, results/fan_sweep.json
"""
import argparse
import csv
import json
import shutil
import time

from ansys.aedt.core import Icepak

from build_motor_model import PROJECT, RESULTS, WORK, WORK_RESULTS, add_steady_setup, build

DESIGN = "Motor_v2_Fan"
P_W = 3.92
R_CA_NAT = (57.587 - 22.005) / 3.92      # v2 steady natural convection (steady_monitors_Motor_v2_Steady.json)


def temps(ipk, v_mps):
    """monitor temperatures of the v_fan = v_mps variation (value() returns ALL variations
    unless one is named - reading entry 0 gave the first speed every time)."""
    out = {}
    for name, mon in ipk.monitor.all_monitors.items():
        res = mon.value(quantity="Temperature", setup="Steady : SteadyState", si_out=False,
                        design_variation_dict={"v_fan": [f"{v_mps}m_per_sec"]})
        vals = [e["Temperature"]["Value"][0] for e in res.values()]
        if len(vals) != 1:
            raise RuntimeError(f"{name}: expected one variation for v={v_mps}, got {res}")
        out[name] = float(vals[0])
    return out


def row_for(ipk, v, solve_min=None, ok=True):
    T = temps(ipk, v)
    r_ca = (T["T_case"] - T["T_ambient"]) / P_W
    return {"v_mps": v, "solve_ok": bool(ok), "solve_min": solve_min,
            "T_winding": round(T["T_winding"], 2), "T_case": round(T["T_case"], 2),
            "T_ambient": round(T["T_ambient"], 2), "R_ca_K_per_W": round(r_ca, 3),
            "R_wc_K_per_W": round((T["T_winding"] - T["T_case"]) / P_W, 3),
            "gain": round(R_CA_NAT / r_ca, 3)}


def write_out(rows):
    with open(RESULTS / "fan_sweep.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    (RESULTS / "fan_sweep.json").write_text(json.dumps(
        {"design": DESIGN, "power_W": P_W, "R_ca_natural_K_per_W": round(R_CA_NAT, 3),
         "inlet": "-Y face of region, uniform velocity +Y", "rows": rows}, indent=2), encoding="utf-8")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--speeds", type=float, nargs="+", default=[0.5, 1.0, 2.0, 3.5])
    ap.add_argument("--turbulent", action="store_true", default=True)
    ap.add_argument("--extract-only", action="store_true", help="re-read solved variations, no solve")
    args = ap.parse_args()

    WORK.mkdir(parents=True, exist_ok=True)
    WORK_RESULTS.mkdir(exist_ok=True)
    RESULTS.mkdir(exist_ok=True)
    ipk = Icepak(project=str(PROJECT), design=DESIGN, version="2025.2", student_version=True,
                 non_graphical=False, new_desktop=True, close_on_exit=False)
    rows = []
    try:
        if "Region" not in ipk.modeler.object_names or len(ipk.modeler.object_names) <= 1:
            ipk["v_fan"] = "1m_per_sec"
            build(ipk, P_W, v2=True, mesh_res=4, fan_inlet="v_fan")
            setup = add_steady_setup(ipk, radiation=True)
            if args.turbulent:
                # forced flow around a bluff body: zero-equation turbulence (Icepak's usual choice)
                for k, v in (("Flow Regime", "Turbulent"), ("Turbulent Model Eqn", "ZeroEquation")):
                    if k in setup.props:
                        setup.props[k] = v
                setup.update()
            ipk.save_project()
            print("built", DESIGN, "objects:", ipk.modeler.object_names)
            print("setup props:", {k: setup.props[k] for k in setup.props if "Flow" in k or "Turb" in k
                                   or "Radiation" in k or "Iteration" in k})

        if args.extract_only:
            for v in args.speeds:
                rows.append(row_for(ipk, v))
                print(rows[-1], flush=True)
            write_out(rows)
            return
        for v in args.speeds:
            ipk["v_fan"] = f"{v}m_per_sec"
            t0 = time.time()
            ok = ipk.analyze(setup="Steady", cores=4)
            rows.append(row_for(ipk, v, round((time.time() - t0) / 60, 1), ok))
            print(rows[-1], flush=True)
            ipk.save_project()
            write_out(rows)
    finally:
        ipk.release_desktop(close_projects=True, close_desktop=True)
        for f in WORK_RESULTS.glob("fan_*"):
            shutil.copy(f, RESULTS / f.name)


if __name__ == "__main__":
    main()
