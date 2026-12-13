"""
Transient heat-up of the 17HS4023 v2 model (natural convection, no fan).

Run:  python transient_heatup.py [--power 3.92] [--stop 3600] [--dt 10] [--design Motor_v2_HeatUp]
Builds a new transient design with the same geometry/assumptions as Motor_v2
(build_motor_model.build(v2=True)), solves 0..stop s with constant power and writes
cooling/ansys/results/heatup_<design>.csv  (time_s, T_winding, T_case, T_ambient in degC)
plus the raw monitor dump heatup_<design>_raw.json.
Temperature fields are saved every --save-every steps (for the 3D pattern / POD step later).
"""
import argparse
import csv
import json
import shutil

from ansys.aedt.core import Icepak

from build_motor_model import PROJECT, RESULTS, WORK, WORK_RESULTS, build

SETUP = "HeatUp"


def monitor_series(ipk: Icepak, setup_sol: str) -> tuple[dict, dict]:
    """Return ({name: (times, temps)}, raw)."""
    series, raw = {}, {}
    for name, mon in ipk.monitor.all_monitors.items():
        val = mon.value(quantity="Temperature", setup=setup_sol, si_out=False)
        raw[name] = val
        entry = next(iter(val.values()))
        temps = entry["Temperature"]["Value"]
        var = entry.get("Variation", {})
        times = None
        for key in ("Time", "time"):
            if key in var:
                vals, unit = var[key][:-1], var[key][-1]
                scale = {"s": 1.0, "ms": 1e-3, "min": 60.0, "h": 3600.0}.get(str(unit), 1.0)
                times = [float(t) * scale for t in vals]
        series[name] = (times, temps)
    return series, raw


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--power", type=float, default=3.92)
    ap.add_argument("--stop", type=float, default=3600.0, help="stop time [s]")
    ap.add_argument("--dt", type=float, default=10.0, help="time step [s]")
    ap.add_argument("--save-every", type=int, default=30, help="save fields every N steps")
    ap.add_argument("--design", default="Motor_v2_HeatUp")
    ap.add_argument("--extract-only", action="store_true")
    ap.add_argument("--solve-existing", action="store_true", help="design already built: solve, then extract")
    args = ap.parse_args()

    WORK.mkdir(parents=True, exist_ok=True)
    ipk = Icepak(project=str(PROJECT), design=args.design, solution_type="Transient", version="2025.2",
                 student_version=True, non_graphical=False, new_desktop=True, close_on_exit=False)
    try:
        if args.solve_existing:
            print("analyze ok:", ipk.analyze(setup=SETUP, cores=4))
            ipk.save_project()
        elif not args.extract_only:
            if set(ipk.modeler.object_names) - {"Region"}:
                raise SystemExit(f"design {args.design} already has geometry - use --extract-only or a new name")
            build(ipk, args.power, v2=True, mesh_res=4)
            setup = ipk.create_setup(SETUP, setup_type="IcepakTransient")
            props = {
                "Include Gravity": True,
                "Flow Regime": "Laminar",
                "Radiation Model": "Discrete Ordinates Model",
                "Start Time": "0s",
                "Stop Time": f"{args.stop:g}s",
                "Time Step": f"{args.dt:g}s",
                "Iterations per Time Step": 20,
                "SaveFieldsType": "Every N Steps",
                "N Steps": str(args.save_every),
            }
            for k, v in props.items():
                setup.props[k] = v
            setup.update()
            ipk.save_project()
            print("transient setup:", {k: setup.props[k] for k in props})
            print("analyze ok:", ipk.analyze(setup=SETUP, cores=4))
            ipk.save_project()

        series, raw = monitor_series(ipk, f"{SETUP} : Transient")
        WORK_RESULTS.mkdir(parents=True, exist_ok=True)
        (WORK_RESULTS / f"heatup_{args.design}_raw.json").write_text(
            json.dumps(raw, indent=1, default=str), encoding="utf-8")
        names = ["T_winding", "T_case", "T_ambient"]
        times = next((series[n][0] for n in names if series.get(n) and series[n][0]), None)
        if times:
            with open(WORK_RESULTS / f"heatup_{args.design}.csv", "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["time_s"] + names)
                for i, t in enumerate(times):
                    w.writerow([t] + [series[n][1][i] for n in names])
            print(f"wrote {len(times)} rows; final:", {n: round(series[n][1][-1], 2) for n in names})
        else:
            print("no time axis found - check the raw json")
        RESULTS.mkdir(exist_ok=True)
        for f in WORK_RESULTS.glob(f"heatup_{args.design}*"):
            shutil.copy2(f, RESULTS / f.name)
    finally:
        ipk.release_desktop(close_projects=True, close_desktop=True)


if __name__ == "__main__":
    main()
