"""
Post-process a solved steady case of motor_17HS4023.aedt.

Run:  python post_steady.py [--port 9332] [--setup Steady] [--keep-open]
  --port       attach to an AEDT session already running with gRPC on that port
               (otherwise a new AEDT Student session is started)
Writes cooling/ansys/results/:
  steady_monitors_<design>_<setup>.json   monitor-point temperatures [degC] + mesh count
  profile_<design>_<setup>.prof          solver profile (contains mesh element count)
  summary_<design>_<setup>*.csv          per-object min/max/mean temperature
"""
import argparse
import json
import re
import shutil

from ansys.aedt.core import Icepak

from build_motor_model import PROJECT, RESULTS, WORK_RESULTS

STUDENT_MESH_LIMIT = 512_000


def monitor_temps(ipk: Icepak, setup: str) -> dict:
    out = {}
    for name, mon in ipk.monitor.all_monitors.items():
        val = mon.value(quantity="Temperature", setup=f"{setup} : SteadyState", si_out=False)
        out[name] = val
    return out


def mesh_count(profile_file: str) -> list[str]:
    lines = []
    with open(profile_file, encoding="utf-8", errors="ignore") as f:
        for line in f:
            if re.search(r"(element|cell|node)s?\b", line, re.I) and re.search(r"\d", line):
                lines.append(line.strip())
    return lines


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=0)
    ap.add_argument("--setup", default="Steady")
    ap.add_argument("--design", default="Motor_NatConv")
    ap.add_argument("--keep-open", action="store_true")
    args = ap.parse_args()

    kw = dict(project=str(PROJECT), design=args.design, version="2025.2", student_version=True)
    if args.port:
        kw.update(new_desktop=False, port=args.port)
    else:
        kw.update(new_desktop=True)
    ipk = Icepak(**kw)
    try:
        WORK_RESULTS.mkdir(parents=True, exist_ok=True)
        tag = f"{args.design}_{args.setup}"
        report = {"design": args.design, "setup": args.setup}

        prof = ipk.export_profile(args.setup, output_file=str(WORK_RESULTS / f"profile_{tag}.prof"))
        report["profile_file"] = str(prof)
        report["mesh_lines"] = mesh_count(prof) if prof else []

        report["monitors"] = monitor_temps(ipk, args.setup)

        ipk.export_summary(output_dir=str(WORK_RESULTS), solution_name=f"{args.setup} : SteadyState",
                           filename=f"summary_{tag}")

        (WORK_RESULTS / f"steady_monitors_{tag}.json").write_text(
            json.dumps(report, indent=2, ensure_ascii=False, default=str), encoding="utf-8")
        shutil.copytree(WORK_RESULTS, RESULTS, dirs_exist_ok=True)
        print(json.dumps(report, indent=2, ensure_ascii=False, default=str)[:4000])
    finally:
        ipk.release_desktop(close_projects=not args.keep_open, close_desktop=not args.keep_open)


if __name__ == "__main__":
    main()
