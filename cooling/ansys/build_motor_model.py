"""
17HS4023 stepper motor - Icepak thermal model (stage 1: motor only, natural convection).

Run:  python build_motor_model.py [--power 3.92] [--solve]
Opens AEDT Student 2025 R2 (GUI), builds the model, saves
~/Documents/Ansoft/cooling_twin/motor_17HS4023.aedt, optionally solves a steady-state case
and writes results to cooling/ansys/results/.

Geometry (mm) - simplified, values are ASSUMPTIONS until measured on the real motor:
  body 42.3 x 42.3 x 23 (axis along +X)
    front cap  (aluminium)  X  0 ..  5
    stator     (steel)      X  5 .. 18
    rear cap   (aluminium)  X 18 .. 23
    winding+rotor core (copper, heat source) cylinder D31, X 3 .. 20
  front boss  D22 x 2 (aluminium), shaft D5 x 24 (steel)
Heat load: holding current, both phases on -> P = 2 * I^2 * R
  0.7 A, R = 4.0 ohm -> 3.92 W
Coordinates: motor centred on the X axis, gravity -Z.
"""
import argparse
from pathlib import Path

from ansys.aedt.core import Icepak

HERE = Path(__file__).resolve().parent
# AEDT cannot write to paths with non-ASCII (Korean) characters, so the .aedt project
# lives in an ASCII work dir; exported results are copied back to HERE/results.
WORK = Path.home() / "Documents" / "Ansoft" / "cooling_twin"
PROJECT = WORK / "motor_17HS4023.aedt"
WORK_RESULTS = WORK / "results"
RESULTS = HERE / "results"

# ---- geometry parameters (mm) ----
W = 42.3          # body width/height
L_FRONT = 5.0     # front cap thickness
L_STATOR = 13.0   # stator stack length
L_REAR = 5.0      # rear cap thickness
L_BODY = L_FRONT + L_STATOR + L_REAR   # 23
D_CORE = 31.0     # winding + rotor region diameter
CORE_X0, CORE_X1 = 3.0, 20.0
D_BOSS, L_BOSS = 22.0, 2.0
D_SHAFT, L_SHAFT = 5.0, 24.0

# ---- sensor (monitor) positions (mm) ----
MONITORS = {
    "T_winding": [(CORE_X0 + CORE_X1) / 2, 0.0, 0.0],          # core centre (virtual sensor)
    "T_case": [L_FRONT + L_STATOR / 2, 0.0, W / 2 - 0.5],     # top face of stator = NTC spot
    "T_ambient": [L_BODY / 2, -W, -W / 2],                     # air beside / below the motor
}


# v2 model refinements (ASSUMPTIONS, to be calibrated against the measured heating curve):
#  - winding+rotor core as an effective material: copper wire + enamel + slot liner + varnish
#    + rotor air gap -> low effective conductivity, so the winding runs hotter than the case
WINDING_EFF = {"thermal_conductivity": "1.5", "mass_density": "5200", "specific_heat": "460"}
#  - black painted / anodised motor body, emissivity ~0.9 (radiation is a large share of
#    the heat loss in natural convection)
BODY_EMISSIVITY = 0.9


def build(ipk: Icepak, power_w: float, v2: bool = False, mesh_res: int = 3,
          fan_inlet: str | None = None) -> None:
    """fan_inlet: name of a design variable (e.g. "v_fan"); the -Y face of the air region then
    becomes a velocity inlet blowing +Y across the motor (cross-flow from the DC propeller fan),
    all other region faces stay pressure openings."""
    m = ipk.modeler
    m.model_units = "mm"
    h = W / 2
    core_mat = "copper"
    if v2:
        if "winding_eff" not in ipk.materials.material_keys:
            ipk.materials.add_material("winding_eff", WINDING_EFF)
        core_mat = "winding_eff"

    front = m.create_box([0, -h, -h], [L_FRONT, W, W], name="FrontCap", material="Al-Extruded")
    stator = m.create_box([L_FRONT, -h, -h], [L_STATOR, W, W], name="Stator", material="steel_1008")
    rear = m.create_box([L_FRONT + L_STATOR, -h, -h], [L_REAR, W, W], name="RearCap", material="Al-Extruded")
    core = m.create_cylinder("X", [CORE_X0, 0, 0], D_CORE / 2, CORE_X1 - CORE_X0,
                             name="WindingCore", material=core_mat)
    m.subtract([front.name, stator.name, rear.name], [core.name], keep_originals=True)
    m.create_cylinder("X", [-L_BOSS, 0, 0], D_BOSS / 2, L_BOSS, name="FrontBoss", material="Al-Extruded")
    m.create_cylinder("X", [-L_BOSS - L_SHAFT, 0, 0], D_SHAFT / 2, L_SHAFT, name="Shaft",
                      material="steel_1008")

    # air region: generous room above (+Z) for the natural-convection plume
    # pad order: [+X, -X, +Y, -Y, +Z, -Z]
    if "Region" in m.object_names:
        m.delete("Region")
    region = m.create_region(pad_value=[150, 100, 150, 150, 300, 100], pad_type="Percentage Offset",
                             name="Region")
    if fan_inlet:
        inlet = min(region.faces, key=lambda f: f.center[1])          # the -Y face
        ipk.assign_openings([f for f in region.faces if f.id != inlet.id])
        ipk.assign_velocity_free_opening(inlet.id, boundary_name="Fan_Inlet",
                                         velocity=["0m_per_sec", fan_inlet, "0m_per_sec"])
    else:
        ipk.assign_openings(region.faces)

    ipk.assign_solid_block("WindingCore", power_assignment=f"{power_w}W", boundary_name="Winding_Heat")

    for name, pos in MONITORS.items():
        ipk.monitor.assign_point_monitor(pos, monitor_quantity="Temperature", monitor_name=name)

    ipk.edit_design_settings(gravity_dir=2, ambient_temperature=22)   # gravity -Z, 22 degC room

    if v2:
        if "black_paint" not in ipk.materials.surface_material_keys:
            ipk.materials.add_surface_material("black_paint", emissivity=BODY_EMISSIVITY)
        ipk.assign_surface_material(["FrontCap", "Stator", "RearCap", "FrontBoss"], "black_paint")
    glob = ipk.mesh.global_mesh_region
    glob.manual_settings = False
    glob.settings["MeshRegionResolution"] = mesh_res
    glob.update()


def add_steady_setup(ipk: Icepak, radiation: bool = False):
    setup = ipk.create_setup("Steady")
    if radiation:
        setup.props["Radiation Model"] = "Discrete Ordinates Model"
    for key, val in (("Include Gravity", True), ("Flow Regime", "Laminar"),
                     ("Include Flow", True), ("Include Temperature", True)):
        if key in setup.props:
            setup.props[key] = val
    for key in ("Convergence Criteria - Max Iterations", "Maximum Iterations"):
        if key in setup.props:
            setup.props[key] = 300
    setup.update()
    return setup


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--power", type=float, default=3.92, help="winding heat load [W]")
    ap.add_argument("--design", default="Motor_NatConv", help="design name (added to the project)")
    ap.add_argument("--v2", action="store_true",
                    help="v2 refinements: effective winding material, emissivity 0.9, DO radiation")
    ap.add_argument("--mesh-res", type=int, default=3, help="global mesh resolution 1..5")
    ap.add_argument("--solve", action="store_true")
    ap.add_argument("--solve-only", action="store_true", help="solve an already built design")
    args = ap.parse_args()

    WORK.mkdir(parents=True, exist_ok=True)
    ipk = Icepak(project=str(PROJECT), design=args.design, version="2025.2",
                 student_version=True, non_graphical=False, new_desktop=True, close_on_exit=False)
    try:
        if args.solve_only:
            print("analyze ok:", ipk.analyze(setup="Steady", cores=4))
            ipk.save_project()
            return
        if ipk.modeler.object_names and set(ipk.modeler.object_names) != {"Region"}:
            raise SystemExit(f"design {args.design} already has geometry - use another --design name")
        build(ipk, args.power, v2=args.v2, mesh_res=args.mesh_res)
        setup = add_steady_setup(ipk, radiation=args.v2)
        ipk.save_project()
        print("objects:", ipk.modeler.object_names)
        print("radiation:", setup.props.get("Radiation Model"),
              "| mesh res:", ipk.mesh.global_mesh_region.settings["MeshRegionResolution"])
        if args.solve:
            ok = ipk.analyze(setup="Steady", cores=4)
            print("analyze ok:", ok)
            ipk.save_project()
            # results (mesh count, monitor temps, object summary): run post_steady.py --design ...
    finally:
        # close AEDT so it does not keep holding the single Student Icepak license
        ipk.release_desktop(close_projects=True, close_desktop=True)


if __name__ == "__main__":
    main()
