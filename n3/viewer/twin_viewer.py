"""
3D digital-twin viewer for the cooling_twin rig (17HS4023 stepper heated at standstill, N3 TMU twin).

Usage:
  python twin_viewer.py --replay ../data/heat_20261213_000513.csv [--speed 10]
  python twin_viewer.py --serial COM3 [--baud 115200]       (port must be free: logger NOT running)
  python twin_viewer.py --udp 5005                           (lines forwarded by serial_logger.py)
  python twin_viewer.py --demo                               (synthetic heat-up + fan, no hardware)
  python twin_viewer.py --replay <csv> --offscreen --shots 60,400,740 [--outdir screenshots]

Options: --trange LO HI | auto (fixed colour range, default 20 45 degC; auto = replay min/max), --alpha-beta <npz>,
         --size W H, --auto-close SEC (interactive test: close the window after SEC seconds).
Keys (replay/demo): space = play/pause, Left/Right = -/+ 30 s, Up/Down = speed x2 / /2,
                    Home = restart; drag the time slider to seek.

Temperature field: T(p) = T_amb + alpha(p)(T_c - T_amb) + beta(p)(T_w - T_c), with T_c the measured
case temperature (Tc_est if the NTC reading is missing) and T_w the twin's virtual winding
temperature Tw_est. alpha/beta from viewer/alpha_beta.npz (Icepak), else an analytic placeholder.
"""
from __future__ import annotations

import argparse
import math
import time
from pathlib import Path

import numpy as np
import pyvista as pv

from data_sources import ReplaySource, SerialSource, SyntheticSource, UdpSource
from field_map import load_alpha_beta_maps, regime_for_fan, temperature
from motor_geometry import (H, L_BODY, MONITORS, PART_IDS, PART_NAMES, build_motor_mesh,
                            motor_outline)

HERE = Path(__file__).resolve().parent
FAN = {0: "off", 1: "50%", 2: "100%"}
HEALTH = {0: ("OK", "#2ca02c"), 1: ("WARN", "#ff9f1a"), 2: ("CRIT", "#e0302b")}
CMAP = "turbo"
BG = "#1e2229"
TXT = "#e8e8e8"


def _fin(v, fallback=math.nan):
    return v if v is not None and math.isfinite(v) else fallback


def _fmt(v, nd=2):
    return "  --  " if v is None or not math.isfinite(v) else f"{v:.{nd}f}"


class TwinViewer:
    def __init__(self, source, trange=(20.0, 60.0), npz=None, off_screen=False,
                 window_size=(1600, 900)):
        self.src = source
        self.lo, self.hi = trange
        self.t_play = getattr(source, "t_min", 0.0)
        self.speed = 10.0
        self.playing = not source.live
        self.last_wall = time.perf_counter()
        self.frame = None
        self.ready = False          # widgets fire callbacks while the scene is still being built

        # ---- meshes + alpha/beta -------------------------------------------------------------
        mesh = build_motor_mesh()
        self.ab_maps, self.ab_desc = load_alpha_beta_maps(np.asarray(mesh.points), npz)
        for key, (a, b) in self.ab_maps.items():      # global + optional fan off/on regime maps
            mesh.point_data[f"alpha_{key}"], mesh.point_data[f"beta_{key}"] = a, b
        # remove the quadrant facing the camera (y < 0, z > 0) so the winding core is visible
        cut = mesh.clip_box(bounds=(-40, 40, -40, 0, 0, 40), invert=True)
        self.surf3d = cut.extract_surface(algorithm=None).clean()
        self.surf3d.point_data["T"] = np.full(self.surf3d.n_points, np.nan)   # grey until data
        # vertical section through the NTC and the winding centre (plane y = 0)
        self.section = mesh.slice(normal="y", origin=(0, 0, 0))
        self.section.point_data["T"] = np.full(self.section.n_points, np.nan)
        # part boundaries on the section plane and on the two cut faces of the 3D view
        sec_l, cut_l = [], []
        for pid in PART_NAMES:
            ps = mesh.extract_cells(np.flatnonzero(mesh.cell_data["part"] == pid)).extract_surface(
                algorithm=None)
            ly = ps.slice(normal="y", origin=(0, 0, 0))
            sec_l.append(ly)
            if ly.n_points:   # y = 0 cut face shows z > 0, z = 0 cut face shows y < 0
                cut_l.append(ly.clip(normal="-z", origin=(0, 0, 0)).translate((0, -0.08, 0)))
            lz = ps.slice(normal="z", origin=(0, 0, 0))
            if lz.n_points:
                cut_l.append(lz.clip(normal="y", origin=(0, 0, 0)).translate((0, 0, 0.08)))
        section_lines, cut_lines = pv.merge(sec_l), pv.merge([c for c in cut_l if c.n_points])

        # ---- plotter layout: big 3D view left, section (top) + predictions (bottom) right --------
        pv.global_theme.font.family = "arial"
        self.pl = pl = pv.Plotter(shape=(2, 2), groups=[(np.s_[:], 0)], col_weights=[2.3, 1],
                                  off_screen=off_screen, window_size=window_size,
                                  border=False, title="cooling_twin - 3D thermal twin")
        pl.set_background(BG)
        sbar = dict(title="T [°C]", vertical=True, position_x=0.915, position_y=0.22, height=0.55,
                    width=0.06, n_labels=6, fmt="%.1f" if self.hi - self.lo < 15 else "%.0f", color=TXT, title_font_size=16,
                    label_font_size=14)

        # 3D view
        pl.subplot(0, 0)
        pl.add_mesh(self.surf3d, scalars="T", cmap=CMAP, clim=(self.lo, self.hi),
                    scalar_bar_args=sbar, smooth_shading=False, nan_color="#5b6270", ambient=0.25, diffuse=0.8,
                    specular=0.15)
        pl.add_mesh(motor_outline(), color="#9aa4b2", line_width=1.2, opacity=0.6)
        pl.add_mesh(cut_lines, color="#20242b", line_width=1.5, opacity=0.8)
        sens = np.array([MONITORS["T_case"], MONITORS["T_winding"]], float)
        pl.add_points(sens, color="white", point_size=12, render_points_as_spheres=True)
        self.sensor_labels = pl.add_point_labels(
            sens + [0, 0, 1.5], ["NTC (T_case)", "winding (virtual)"], font_size=14,
            text_color="white", shape_color="#30353f", shape_opacity=0.7, show_points=False,
            always_visible=True)
        self.fan_actors = []
        # cross-flow from the DC propeller fan: blows +Y onto the -Y face (Icepak inlet face)
        for k, xa in enumerate((1.5, L_BODY / 2, L_BODY - 1.5)):
            arr = pv.Arrow(start=(xa, -H - 22, -11.0), direction=(0, 1, 0), scale=19,
                           tip_length=0.3, tip_radius=0.08, shaft_radius=0.03)
            self.fan_actors.append((k, pl.add_mesh(arr, color="#7fd3ff", opacity=0.85)))
            self.fan_actors[-1][1].visibility = False
        self.fan_label = pl.add_point_labels(np.array([[L_BODY / 2, -H - 24, -15.0]]), ["fan air"],
                                             font_size=13, text_color="#7fd3ff", shape=None,
                                             show_points=False, always_visible=True)
        self.fan_label.visibility = False
        pl.camera_position = [(-88, -132, 66), (-14, -10, 4), (0, 0, 1)]
        pl.camera.zoom(1.0)
        self.hud = self._text(pl, (0.012, 0.985), 12, font="courier")
        self.health_txt = self._text(pl, (0.86, 0.985), 20, bold=True, right=True)
        self.status_txt = self._text(pl, (0.012, 0.15), 11, color="#aab2bf", top=False)
        self.slider = None
        if not source.live:
            self.slider = pl.add_slider_widget(
                self._on_slider, rng=[source.t_min, max(source.t_max, source.t_min + 1)],
                value=source.t_min, title="", pointa=(0.05, 0.07), pointb=(0.62, 0.07),
                style="modern", fmt="%.0f s", color=TXT, interaction_event="always",
                slider_width=0.015, tube_width=0.006, title_height=0.025)

        # section heatmap
        pl.subplot(0, 1)
        pl.add_mesh(self.section, scalars="T", cmap=CMAP, clim=(self.lo, self.hi),
                    show_scalar_bar=False, lighting=False, nan_color="#5b6270")
        pl.add_mesh(section_lines, color="black", line_width=1.0)
        pl.add_points(sens, color="white", point_size=9, render_points_as_spheres=True)
        self._text(pl, (0.03, 0.97), 12, color=TXT).input = "Section y = 0 (shaft on the left)"
        self.sec_txt = self._text(pl, (0.03, 0.03), 11, color=TXT, top=False)
        pl.view_xz()
        pl.camera.parallel_projection = True
        pl.reset_camera()
        pl.camera.zoom(1.05)

        # 10-minute predictions per fan mode
        pl.subplot(1, 1)
        self.chart = pv.Chart2D(x_label="fan mode", y_label="T_case [°C]")
        self.chart.background_color = BG
        x = np.arange(3, dtype=float)
        # VTK places several bar plots of one chart side by side around the same x
        self.bar10 = self.chart.bar(x, [self.lo] * 3, color="#ffb347", label="in 10 min")
        self.barss = self.chart.bar(x, [self.lo] * 3, color="#6fa8dc", label="steady state")
        self.now_line = self.chart.line([-0.5, 2.5], [self.lo, self.lo], color="white", width=2,
                                        style="--", label="T_case now")
        ax = self.chart.x_axis
        ax.tick_locations, ax.tick_labels, ax.range = [0, 1, 2], ["off", "50%", "100%"], [-0.5, 2.5]
        self.chart.y_axis.range = [self.lo, self.hi]
        for a_ in (self.chart.x_axis, self.chart.y_axis):
            a_.pen.color = TXT
            a_.label_size, a_.tick_label_size = 14, 13
            a_.GetLabelProperties().SetColor(0.9, 0.9, 0.9)
            a_.GetTitleProperties().SetColor(0.9, 0.9, 0.9)
        self.chart.legend.GetLabelProperties().SetColor(0.1, 0.1, 0.1)
        self.chart.title = "Predictions per fan mode"
        self.chart.GetTitleProperties().SetColor(0.9, 0.9, 0.9)
        self.chart.GetTitleProperties().SetFontSize(15)
        pl.add_chart(self.chart)
        pl.subplot(0, 0)
        self.ready = True

        # ---- keys ----------------------------------------------------------------------------
        if not source.live:
            pl.add_key_event("space", self._toggle)
            pl.add_key_event("Right", lambda: self._seek(+30))
            pl.add_key_event("Left", lambda: self._seek(-30))
            # PyVista binds Up/Down to camera zoom by default and add_key_event appends, so
            # drop the defaults first; otherwise each press would also zoom the 3D view.
            for key in ("Up", "Down"):
                pl.clear_events_for_key(key)
            pl.add_key_event("Up", lambda: self._speed(2.0))
            pl.add_key_event("Down", lambda: self._speed(0.5))
            pl.add_key_event("Home", lambda: self._seek(-1e12))

    # ---------------------------------------------------------------------------------------
    @staticmethod
    def _text(pl, pos, size, color=TXT, bold=False, right=False, top=True, font="arial"):
        """Text actor anchored in normalized viewport coordinates of the active subplot."""
        actor = pl.add_text("", position=(0, 0), font_size=size, color=color, font=font)
        actor.GetPositionCoordinate().SetCoordinateSystemToNormalizedViewport()
        actor.SetPosition(*pos)
        p = actor.GetTextProperty()
        p.SetBold(bold)
        p.SetJustificationToRight() if right else p.SetJustificationToLeft()
        p.SetVerticalJustificationToTop() if top else p.SetVerticalJustificationToBottom()
        return actor

    def _on_slider(self, value):
        if not self.ready:
            return
        self.t_play = float(value)
        self.update(self.src.frame_at(self.t_play))

    def _toggle(self):
        self.playing = not self.playing

    def _seek(self, dt):
        self.t_play = min(max(self.t_play + dt, self.src.t_min), self.src.t_max)
        self.update(self.src.frame_at(self.t_play))

    def _speed(self, k):
        self.speed = min(max(self.speed * k, 0.25), 512.0)
        self.update(self.frame)

    # ---------------------------------------------------------------------------------------
    def update(self, fr: dict | None):
        if fr is None:
            self.hud.input = "waiting for data ..."
            self.status_txt.input = self.src.last_message
            return
        self.frame = fr
        t_amb = _fin(fr.get("T_amb"), 22.0)
        t_c = _fin(fr.get("T_case"), _fin(fr.get("Tc_est"), t_amb))
        t_w = _fin(fr.get("Tw_est"), t_c)
        fan = int(_fin(fr.get("fan"), 0))
        key = regime_for_fan(fan, self.ab_maps)
        for m in (self.surf3d, self.section):
            m.point_data["T"][:] = temperature(m.point_data[f"alpha_{key}"], m.point_data[f"beta_{key}"],
                                               t_amb, t_c, t_w)
            m.Modified()
        t_max = float(np.max(self.section.point_data["T"]))

        rec = int(_fin(fr.get("fan_rec"), 0))
        health = int(_fin(fr.get("health"), -1))
        drv = int(_fin(fr.get("drv_on"), 0))
        if self.src.live:
            play = "LIVE"
        else:
            play = f"{'PLAY' if self.playing else 'PAUSE'} x{self.speed:g}"
        sd = fr.get("R_ca_sd")
        lines = [
            f"t        {fr.get('t_rel', math.nan):8.1f} s   {play}   (board t_s {_fmt(fr.get('t_s'), 0)})",
            f"T_case   meas {_fmt(fr.get('T_case'))}  est {_fmt(fr.get('Tc_est'))} °C",
            f"T_wind   {_fmt(t_w)} °C   (virtual sensor)",
            f"T_amb    {_fmt(t_amb)} °C",
            f"R_ca     {_fmt(fr.get('R_ca'), 2)} ± {_fmt(sd, 2)} K/W   now {_fmt(fr.get('R_ca_now'), 2)}",
            f"P_heat   {_fmt(fr.get('P_W'), 2)} W    driver {'ON' if drv else 'OFF'}",
            f"fan      {FAN.get(fan, '?'):4s}   requested {FAN.get(rec, '?')}   {_fmt(fr.get('fan_rpm'), 0)} rpm",
            "10 min   off {}  50% {}  100% {}".format(
                _fmt(fr.get("Tc10_off"), 1), _fmt(fr.get("Tc10_50"), 1), _fmt(fr.get("Tc10_100"), 1)),
        ]
        self.hud.input = "\n".join(lines)
        name, col = HEALTH.get(health, ("?", "#888888"))
        sev = int(_fin(fr.get("sev"), -1))          # THERM_HEALTH sent to the flight side
        if sev in (2, 3):
            name, col = ("COOLING WARNING", "#f59e0b") if sev == 2 else ("DIVERT", "#ef4444")
        self.health_txt.input = name if sev in (2, 3) else f"HEALTH {name}"
        self.health_txt.GetTextProperty().SetColor(pv.Color(col).float_rgb)
        self.status_txt.input = f"{self.src.last_message}\nfield: {self.ab_desc} / map: {key}"  # VTK built-in font draws "[" as "(" and "|" forces a wider fallback font
        self.sec_txt.input = f"max {t_max:.1f} °C   T_w {t_w:.1f}   T_c {t_c:.1f}   T_amb {t_amb:.1f}"

        for k, actor in self.fan_actors:
            actor.visibility = fan == 2 or (fan == 1 and k == 1)
            actor.prop.opacity = 0.9 if fan == 2 else 0.6
        self.fan_label.visibility = fan > 0

        x = np.arange(3, dtype=float)
        p10 = [_fin(fr.get(k), self.lo) for k in ("Tc10_off", "Tc10_50", "Tc10_100")]
        pss = [_fin(fr.get(k), self.lo) for k in ("Tss_off", "Tss_50", "Tss_100")]
        self.bar10.update(x, np.clip(p10, self.lo, self.hi))
        self.barss.update(x, np.clip(pss, self.lo, self.hi))
        self.now_line.update([-0.5, 2.5], [t_c, t_c])
        self.chart.title = f"Predictions per fan mode  (requested: {FAN.get(rec, '?')})"
        if self.slider is not None:
            self.slider.GetRepresentation().SetValue(fr.get("t_rel", self.t_play))

    def tick(self, *_):
        now = time.perf_counter()
        dt, self.last_wall = now - self.last_wall, now
        if self.src.live:
            fr = self.src.poll()
            if fr is not self.frame:
                self.update(fr)
            elif fr is None:
                self.status_txt.input = self.src.last_message
        elif self.playing:
            self.t_play += dt * self.speed
            if self.t_play >= self.src.t_max:
                self.t_play, self.playing = self.src.t_max, False
            self.update(self.src.frame_at(self.t_play))
        self.pl.render()

    # ---------------------------------------------------------------------------------------
    def run(self, auto_close: float | None = None, shot: Path | None = None):
        """Interactive window. Own event loop (VTK Win32 timers created before the window exists
        never fire): process window events, advance playback / poll live data, render, ~30 fps."""
        self.update(self.src.frame_at(self.t_play) if not self.src.live else self.src.poll())
        self.pl.show(interactive_update=True, auto_close=False)
        iren = self.pl.iren.interactor
        t_start = time.perf_counter()
        self.last_wall = t_start
        while True:
            iren.ProcessEvents()
            if self.pl._closed or self.pl.render_window is None or iren.GetDone():
                break
            self.tick()
            if auto_close and time.perf_counter() - t_start > auto_close:
                if shot:
                    self.pl.screenshot(str(shot))
                    print("saved", shot)
                break
            time.sleep(0.03)
        if not self.pl._closed:
            self.pl.close()

    def screenshots(self, times, outdir: Path, stem: str):
        outdir.mkdir(parents=True, exist_ok=True)
        self.playing = False
        self.update(self.src.frame_at(times[0]))
        self.pl.show(auto_close=False, interactive=False)
        paths = []
        for t in times:
            self.t_play = t
            self.update(self.src.frame_at(t))
            self.pl.render()
            p = outdir / f"{stem}_t{int(round(t)):05d}.png"
            self.pl.screenshot(str(p))
            paths.append(p)
            print("saved", p)
        self.pl.close()
        return paths

    def live_screenshot(self, seconds: float, path: Path):
        """Off-screen check of a live source: poll for `seconds`, then save one screenshot."""
        self.pl.show(auto_close=False, interactive=False)
        t_end = time.perf_counter() + seconds
        while time.perf_counter() < t_end:
            self.tick()
            time.sleep(0.05)
        path.parent.mkdir(parents=True, exist_ok=True)
        self.pl.screenshot(str(path))
        print("saved", path)
        self.pl.close()


def auto_range(src) -> tuple[float, float]:
    """Colour range covering every temperature of a replay (fixed for the whole replay)."""
    vals = [fr.get(k, math.nan) for fr in src.frames for k in ("T_amb", "T_case", "Tw_est", "Tc_est")]
    vals = np.array([v for v in vals if math.isfinite(v)])
    if vals.size == 0:                      # e.g. log taken before the twin was valid (all nan)
        return 20.0, 60.0
    lo, hi = float(np.floor(vals.min() - 0.5)), float(np.ceil(vals.max() + 0.5))
    return lo, max(hi, lo + 1.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--replay", type=Path, help="CSV written by tools/serial_logger.py")
    g.add_argument("--serial", metavar="PORT", help="live firmware stream, e.g. COM3")
    g.add_argument("--udp", type=int, metavar="PORT", help="listen for forwarded lines on UDP PORT")
    g.add_argument("--demo", action="store_true", help="synthetic heat-up (2.7 W) + fan at 40 min")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--speed", type=float, default=10.0, help="replay speed factor (default 10)")
    ap.add_argument("--trange", nargs="+", default=["20", "45"], metavar="LO HI|auto",
                    help="fixed colour range in degC (default 20 45); 'auto' = min/max of the replay")
    ap.add_argument("--alpha-beta", type=Path, default=None, help="alpha/beta npz (default viewer/alpha_beta.npz)")
    ap.add_argument("--size", type=int, nargs=2, default=(1600, 900), metavar=("W", "H"))
    ap.add_argument("--offscreen", action="store_true", help="no window: save screenshots and exit")
    ap.add_argument("--shots", default="", help="replay times [s] for --offscreen, e.g. 60,400,740")
    ap.add_argument("--live-seconds", type=float, default=5.0, help="--offscreen live: listen this long")
    ap.add_argument("--outdir", type=Path, default=HERE / "screenshots")
    ap.add_argument("--auto-close", type=float, default=None, help=argparse.SUPPRESS)
    args = ap.parse_args()
    if args.trange != ["auto"]:
        try:
            if len(args.trange) != 2:
                raise ValueError
            lo, hi = float(args.trange[0]), float(args.trange[1])
        except ValueError:
            ap.error("--trange needs LO HI (numbers) or auto")
        if not (math.isfinite(lo) and math.isfinite(hi) and lo < hi):
            ap.error("--trange needs LO < HI")

    if args.replay:
        src, stem = ReplaySource(args.replay), args.replay.stem
    elif args.demo:
        src, stem = SyntheticSource(), "demo"
    elif args.serial:
        src, stem = SerialSource(args.serial, args.baud).start(), f"serial_{args.serial}"
    else:
        src, stem = UdpSource(args.udp).start(), f"udp_{args.udp}"

    if args.trange[0] == "auto" and not src.live:
        tr = auto_range(src)
    elif args.trange[0] == "auto":
        tr = (20.0, 60.0)
    else:
        tr = (lo, hi)
    v = TwinViewer(src, trange=tr, npz=args.alpha_beta, off_screen=args.offscreen,
                   window_size=tuple(args.size))
    v.speed = args.speed
    try:
        if args.offscreen:
            if src.live:
                v.live_screenshot(args.live_seconds, args.outdir / f"{stem}.png")
            else:
                times = [float(s) for s in args.shots.split(",") if s.strip()] or \
                        list(np.linspace(src.t_min, src.t_max, 3))
                v.screenshots(times, args.outdir, stem)
        else:
            shot = args.outdir / f"{stem}_interactive.png" if args.auto_close else None
            v.run(auto_close=args.auto_close, shot=shot)
    finally:
        if src.live:
            src.close()


if __name__ == "__main__":
    main()
