"""
PC monitor / logger for the N3 (TMU) thermal-twin firmware: reads the CSV stream from the
ST-Link virtual COM port, saves it to cooling/data/heat_<timestamp>.csv and shows a live view.

Run:   python serial_logger.py --3d            graph + 3D temperature field together (N3 port found automatically)
       python serial_logger.py COM3            graph only (ports: --list)
       python serial_logger.py --3d --replay ../data/heat_20261206_161028.csv --speed 20    recorded data, no board
Keys in the plot window (click the plot first; Korean IME is fine):
  e = heating on,  d = off,  r = reset time (graph restarts, CSV keeps every row)
  k = reset twin,  s = twin + N4 status,  a = AUTO fan (on at 35 C case, off below 32 C),
  x = demo fault: the fan stops,  v = demo fault: N4 does not answer and the fan stops,
  c = end the demo fault and reset all latches (over-temperature, N4 fan fault, divert event),  0 / 1 / 2 = manual fan (off / 50 % / 100 %)
  z = show / hide the offline Icepak curve (--icepak)
Graph:  red dashed  = the motor WITHOUT the fan (twin estimate, starts when the fan starts; see twin_story.py)
        purple line = 10-min forecasts, drawn at the time they were made for (left of now: check them against blue)
Picture of a log without opening windows:  python serial_logger.py --replay ../data/heat_x.csv --png out.png
       only a part of it:  --span 23:00:00 23:45:17 (pc_time)
"""
import argparse
import csv
import os
import socket
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import matplotlib.pyplot as plt
import serial
import serial.tools.list_ports
from matplotlib.animation import FuncAnimation

import twin_story

N3_STLINK = "066EFF545351857087181714"      # ST-Link serial number of the N3 board; another board: change this or give the port
UDP_ADDR = ("127.0.0.1", 5005)              # every line is also sent here for viewer/twin_viewer.py --udp 5005
VIEWER = Path(__file__).resolve().parent.parent / "viewer" / "twin_viewer.py"
DATA_DIR = Path(__file__).resolve().parent.parent / "data"
SEND_KEYS = ("e", "d", "k", "s", "a", "c", "x", "v", "0", "1", "2")
LOCAL_KEYS = ("r", "z")
KO = {"ㄷ": "e", "ㅇ": "d", "ㄱ": "r", "ㅋ": "z", "ㅏ": "k", "ㄴ": "s", "ㅁ": "a", "ㅊ": "c", "ㅌ": "x", "ㅍ": "v"}
HEALTH = {-1: ("데이터 없음", "tab:red"), 0: ("정상", "tab:green"), 1: ("주의", "tab:orange"), 2: ("위험", "tab:red")}
FAN = {0: "꺼짐", 1: "50%", 2: "100%"}
DEFAULT_HEADER = ("t_s,T_case,T_case2,T_amb,I_A,drv_on,adc_case,Tw_est,Tc_est,R_ca,R_ca_sd,P_W,fan,"
                  "Tc10_off,Tc10_50,Tc10_100,Tss_off,Tss_50,Tss_100,fan_rec,health,rej,R_ca_now,fan_rpm,fan_state,sev,event")
# R_ca_now, fan_rpm, fan_state, sev, event were appended later: older firmware simply has no such column (read as nan)
FAN_STATE = {0: "INIT", 1: "NORMAL", 2: "DEGRADED", 3: "FAULT"}   # from the N4 fan board
# THERM_HEALTH severity sent to the flight side (N3 -> N1)
SEV = {0: ("비행: 준비 중", "gray"), 1: ("비행: 정상", "tab:green"), 2: ("비행: 냉각 이상 경고", "tab:orange"),
       3: ("비행: 냉각 고장 → 회항 요청", "tab:red"), 4: ("비행: 냉각 상태를 알 수 없음", "tab:purple")}
R_CA0 = 8.63          # app.c TWIN_PARAMS.r_ca0 (fan off, at dT_ref 35 K)

plt.rcParams["keymap.quit"] = []
plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]     # Korean labels
plt.rcParams["axes.unicode_minus"] = False
for _k in list(plt.rcParams):
    if _k.startswith("keymap."):
        plt.rcParams[_k] = [k for k in plt.rcParams[_k] if k not in SEND_KEYS + LOCAL_KEYS]


class ReplayPort:
    """Looks like a serial port but plays a logged CSV (pc_time,t_rel_s,<firmware columns>)."""

    def __init__(self, path, speed, span=None):
        with open(path, newline="", encoding="utf-8") as f:
            head, *rows = [r for r in csv.reader(f) if len(r) > 2]
        if span:
            rows = [r for r in rows if span[0] <= r[0][11:] <= span[1]]
        rows = [r[2:] for r in [head] + rows]
        self.lines, self.delay, self.done = iter(rows), 1.0 / max(speed, 0.1), False

    def readline(self):
        time.sleep(self.delay)
        row = next(self.lines, None)
        self.done = row is None
        return ",".join(row or []).encode()

    def write(self, data):
        print("(replay: no board, key ignored)")

    def close(self):
        pass


def find_n3():
    for p in serial.tools.list_ports.comports():
        if (p.serial_number or "").upper() == N3_STLINK:
            return p.device
    return None


def reader(ser, st, out_csv, stop, use_udp=True):
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["pc_time", "t_rel_s"] + DEFAULT_HEADER.split(","))
        while not stop.is_set():
            line = ser.readline().decode("utf-8", errors="ignore").strip()
            if not line:
                continue
            try:
                if use_udp:
                    udp.sendto(line.encode(), UDP_ADDR)
            except OSError:
                pass                                # nobody listening: the graph works alone
            if line.startswith("#"):
                print(line)
                continue
            parts = line.split(",")
            if parts[0] == "t_s":
                st["cols"] = {name: i for i, name in enumerate(parts)}
                if ",".join(parts) != DEFAULT_HEADER:
                    w.writerow(["pc_time", "t_rel_s"] + parts)
                continue
            try:
                vals = [float(p) for p in parts]
            except ValueError:
                continue
            with st["lock"]:
                t_board = vals[0]
                if st["origin"] is None:
                    st["origin"] = t_board
                elif st["last_board_t"] is not None and t_board < st["last_board_t"] - 0.5:
                    print("# board time restarted -> graph reset")
                    st["origin"] = t_board
                    st["start"] = len(st["rows"])
                st["last_board_t"] = t_board
                drv = int(vals[5]) if len(vals) > 5 else 0
                if drv != st.get("drv"):
                    print(f"== driver state from board: {'ON (heating)' if drv else 'OFF'} ==")
                    st["drv"] = drv
                t_rel = t_board - st["origin"]
                st["rows"].append((t_rel, vals))
                n = len(st["rows"])
            w.writerow([datetime.now().isoformat(timespec="seconds"), f"{t_rel:.1f}"] + parts)
            f.flush()
            if n % 10 == 0:
                c = st["cols"]
                g = lambda k: vals[c[k]] if k in c and c[k] < len(vals) else float("nan")
                print(f"t={t_rel:7.1f}s  Tc meas {g('T_case'):6.2f}  est {g('Tc_est'):6.2f}  "
                      f"Tw(virtual) {g('Tw_est'):6.2f}  amb {g('T_amb'):6.2f}  R_ca {g('R_ca'):5.2f}  "
                      f"P {g('P_W'):.1f}W  drv {drv}")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--icepak", help="Icepak heat-up CSV to overlay (time_s,T_winding,T_case,T_ambient)")
    ap.add_argument("--3d", dest="view3d", action="store_true", help="also open the 3D temperature field window")
    ap.add_argument("--trange", nargs=2, default=["20", "45"], metavar=("LO", "HI"), help="3D colour range in degC")
    ap.add_argument("--replay", type=Path, help="play a logged CSV instead of reading the board")
    ap.add_argument("--speed", type=float, default=20.0, help="replay speed factor")
    ap.add_argument("--span", nargs=2, metavar=("HH:MM:SS", "HH:MM:SS"), help="with --replay: only this part of the log")
    ap.add_argument("--png", type=Path, help="with --replay: save the final graph as a picture and exit")
    args = ap.parse_args()
    if args.png and not args.replay:
        ap.error("--png needs --replay")

    if not args.list and not args.port and not args.replay:
        args.port = find_n3()
        print("N3 board on", args.port) if args.port else print("N3 board not found. Serial ports:")
    if args.list or not (args.port or args.replay):
        for p in serial.tools.list_ports.comports():
            print(p.device, "-", p.description)
        return

    if args.replay:
        out_csv = os.devnull
        ser = ReplayPort(args.replay, 1e9 if args.png else args.speed, args.span)
    else:
        DATA_DIR.mkdir(exist_ok=True)
        out_csv = DATA_DIR / f"heat_{datetime.now():%Y%m%d_%H%M%S}.csv"
        ser = serial.Serial(args.port, args.baud, timeout=1)
        time.sleep(0.5)
        ser.reset_input_buffer()
    viewer = None
    if args.view3d and not args.png:
        viewer = subprocess.Popen([sys.executable, str(VIEWER), "--udp", str(UDP_ADDR[1]), "--trange", *args.trange,
                                   "--size", "1600", "900"])
    st = {"lock": threading.Lock(), "rows": [], "start": 0, "origin": None, "last_board_t": None,
          "show_icepak": False,
          "cols": {n: i for i, n in enumerate(DEFAULT_HEADER.split(","))}}   # header is only sent at boot
    stop = threading.Event()
    threading.Thread(target=reader, args=(ser, st, out_csv, stop, not args.png), daemon=True).start()
    print("logging to", out_csv)
    print("keys (click the graph first): e=heat on d=off r=reset time k=reset twin s=status c=clear fault/reset a=auto fan 0/1/2=manual fan x/v=demo fault z=Icepak")
    ser.write(b"s")

    icepak = None
    if args.icepak:
        with open(args.icepak, encoding="utf-8") as f:
            r = list(csv.DictReader(f))
        icepak = ([float(x["time_s"]) / 60 for x in r], [float(x["T_case"]) for x in r],
                  [float(x["T_ambient"]) for x in r])

    if args.png:
        plt.switch_backend("Agg")
    fig, (ax, ax2) = plt.subplots(2, 1, figsize=(12, 8), sharex=True,
                                  gridspec_kw={"height_ratios": [3.4, 1]})
    l_case, = ax.plot([], [], color="tab:blue", alpha=0.35, lw=1, label="케이스 온도 (센서)")
    l_tc, = ax.plot([], [], color="tab:blue", lw=2.5, label="케이스 온도 (트윈)")
    l_tw, = ax.plot([], [], color="tab:gray", lw=1.5, label="권선 온도 (트윈 계산)")
    l_amb, = ax.plot([], [], color="tab:orange", lw=1.5, label="주변 온도 (센서)")
    l_nofan, = ax.plot([], [], "--", color="tab:red", lw=2.5, label="팬이 없었다면 (트윈 계산)")
    l_pred, = ax.plot([], [], color="tab:purple", lw=2, alpha=0.8, label="10분 전에 예측한 온도")
    l_next, = ax.plot([], [], "o", color="tab:purple", ms=8, label="지금 예측한 10분 뒤")
    l_now = ax.axvline(0, color="gray", lw=1, ls=":")
    ax.axhline(twin_story.FAN_ON_C, color="tab:green", lw=1, ls="-.", label=f"팬 켜는 온도 {twin_story.FAN_ON_C:.0f} °C")
    story = ax.text(0.5, 0.985, "", transform=ax.transAxes, ha="center", va="top", fontsize=15, fontweight="bold",
                    linespacing=1.5, bbox=dict(boxstyle="round", facecolor="white", edgecolor="tab:red", alpha=0.9))
    flight = ax.text(0.01, 0.975, "", transform=ax.transAxes, ha="left", va="top", fontsize=14, fontweight="bold",
                     color="white", bbox=dict(boxstyle="round", facecolor="gray", edgecolor="none"))
    l_ice = None
    if icepak:
        l_ice, = ax.plot(icepak[0], icepak[1], "--", color="gray", label="Icepak 해석 곡선")
        l_ice.set_visible(False)
    ax.set_ylabel("온도 [°C]")
    ax.grid(True)
    ax.legend(loc="lower right", fontsize=9, ncol=2)
    title = ax.set_title("데이터 기다리는 중…", fontsize=11)
    badge = ax.text(0.01, 0.03, "데이터 없음", transform=ax.transAxes, ha="left", va="bottom",
                    fontsize=10, fontweight="bold", color="white",
                    bbox=dict(boxstyle="round", facecolor="gray", edgecolor="none"))
    l_rca, = ax2.plot([], [], color="tab:green", lw=2, label="R_ca 추정값 (팬 꺼짐 기준)")
    l_rnow, = ax2.plot([], [], color="tab:green", ls="--", lw=1, label="지금 실제로 적용되는 값")
    band = [None]
    ax2.axhline(R_CA0, color="gray", ls=":", lw=1, label=f"Icepak 값 {R_CA0}")
    ax2.set_xlabel("시간 [분]")
    ax2.set_ylabel("R_ca [K/W]\n(작을수록 잘 식음)", fontsize=9)
    ax2.grid(True)
    ax2.legend(loc="upper left", fontsize=8)

    def on_key(ev):
        k = KO.get(ev.key, ev.key.lower() if ev.key and len(ev.key) == 1 else ev.key)
        if k in SEND_KEYS:
            ser.write(k.encode())
            print(f"-> sent '{k}'")
        elif k == "r":
            with st["lock"]:
                st["start"] = len(st["rows"])
                st["origin"] = None
            ser.write(b"r")
            print("-> time reset (graph restarted)")
        elif k == "z":
            st["show_icepak"] = not st["show_icepak"]
    fig.canvas.mpl_connect("key_press_event", on_key)

    def col(rows, name):
        c = st["cols"].get(name)
        return [v[c] if c is not None and c < len(v) else float("nan") for _, v in rows]

    ghost = {"start": -1, "n": 0, "w": None, "fill": None}

    def update(_):
        with st["lock"]:
            start = st["start"]
            rows = st["rows"][start:]
        if l_ice is not None:
            l_ice.set_visible(st["show_icepak"])
        if not rows:
            title.set_text("데이터 기다리는 중…")
            fig.canvas.draw_idle()
            return
        t = [r[0] / 60 for r in rows]
        tc, ta = col(rows, "T_case"), col(rows, "T_amb")
        tce, twe, rca = col(rows, "Tc_est"), col(rows, "Tw_est"), col(rows, "R_ca")
        rsd = col(rows, "R_ca_sd")
        l_case.set_data(t, tc)
        l_tc.set_data(t, tce)
        l_tw.set_data(t, twe)
        l_amb.set_data(t, ta)
        l_rca.set_data(t, rca)
        l_rnow.set_data(t, col(rows, "R_ca_now"))
        if band[0] is not None:
            band[0].remove()
        lo = [a - b for a, b in zip(rca, rsd)]
        hi = [a + b for a, b in zip(rca, rsd)]
        band[0] = ax2.fill_between(t, lo, hi, color="tab:green", alpha=0.15)

        last = rows[-1][1]
        c = st["cols"]
        g = lambda k: last[c[k]] if k in c and c[k] < len(last) else float("nan")
        fan = int(g("fan")) if g("fan") == g("fan") else 0
        pred = g(["Tc10_off", "Tc10_50", "Tc10_100"][fan]) if "Tc10_off" in c else float("nan")
        l_next.set_data([t[-1] + 10], [pred])
        l_now.set_xdata([t[-1], t[-1]])

        # ---- what a thermostat cannot show (twin_story.py) ----
        if ghost["start"] != start or ghost["n"] > len(rows):
            ghost.update(start=start, n=0, w=twin_story.NoFan())
        for x, v in rows[ghost["n"]:]:
            q = lambda k: v[c[k]] if k in c and c[k] < len(v) else float("nan")
            m = q("fan")
            ghost["w"].feed(x / 60, q("Tw_est"), q("Tc_est"), q("R_ca"), q("P_W"), q("T_amb"), int(m) if m == m else 0)
        ghost["n"] = len(rows)
        nofan = ghost["w"].y
        l_nofan.set_data(t, nofan)
        if ghost["fill"] is not None:
            ghost["fill"].remove()
        ghost["fill"] = ax.fill_between(t, tce, nofan, where=[a == a and a > b for a, b in zip(nofan, tce)],
                                        color="tab:red", alpha=0.12, lw=0)
        fans, drvs = col(rows, "fan"), col(rows, "drv_on")
        ten = [col(rows, k) for k in ("Tc10_off", "Tc10_50", "Tc10_100")]
        made = [ten[int(m)][i] if m == m and 0 <= m <= 2 else float("nan") for i, m in enumerate(fans)]
        px, py, done = twin_story.forecasts(t, tce, made, list(zip(fans, drvs)))
        l_pred.set_data(px, py)
        msg = []
        if nofan[-1] == nofan[-1]:
            msg.append(f"팬이 없었다면 {nofan[-1]:.1f} °C   지금 {tce[-1]:.1f} °C   →   팬 효과 {tce[-1] - nofan[-1]:+.1f} °C")
        elif g("drv_on") and fan == 0:
            eta = twin_story.eta_min(g("Tw_est"), g("Tc_est"), g("R_ca"), g("P_W"), g("T_amb"))
            msg.append(f"트윈 예측: 약 {eta:.0f}분 뒤 {twin_story.FAN_ON_C:.0f} °C 도달" if eta is not None and eta >= 1 else
                       f"트윈 예측: 곧 {twin_story.FAN_ON_C:.0f} °C 도달" if eta is not None else
                       f"트윈 예측: 1시간 안에 {twin_story.FAN_ON_C:.0f} °C에 도달하지 않음")
        if done:
            msg.append(f"10분 예측 평균 오차 {sum(abs(e) for e, *_ in done) / len(done):.1f} °C"
                       f"  (최대 {max(abs(e) for e, *_ in done):.1f} °C)")
        story.set_text("\n".join(msg))
        story.set_visible(bool(msg))

        if l_ice is not None and st["show_icepak"]:
            amb0 = ta[0] if ta[0] == ta[0] else icepak[2][0]
            l_ice.set_ydata([v - icepak[2][0] + amb0 for v in icepak[1]])
        ys = [v for v in tc + tce + twe + ta + nofan + py + [pred] if v == v and -40 < v < 150]
        if st["show_icepak"] and l_ice is not None:
            ys += list(l_ice.get_ydata())
        if ys:
            span = max(ys) - min(ys) + 2
            ax.set_ylim(min(ys) - 0.30 * span, max(ys) + 0.22 * span)      # room for the badge / message box
        xmax = max(1.0, t[-1] + 11)
        if st["show_icepak"] and l_ice is not None:
            xmax = max(xmax, icepak[0][-1])
        ax.set_xlim(0, xmax)
        rv = [v for v in lo + hi if v == v and 0 < v < 60]
        if rv:
            ax2.set_ylim(min(rv + [R_CA0]) - 0.5, max(rv + [R_CA0]) + 0.5)

        title.set_text(f"{t[-1]:.1f}분   케이스 {g('T_case'):.2f} °C   권선(계산) {g('Tw_est'):.1f} °C   "
                       f"주변 {g('T_amb'):.2f} °C   R_ca {g('R_ca'):.2f} K/W   발열 {g('P_W'):.1f} W")
        h = int(g("health")) if g("health") == g("health") else -1
        rec = int(g("fan_rec")) if g("fan_rec") == g("fan_rec") else 0
        name, color = HEALTH.get(h, ("?", "gray"))
        drv = "가열 켜짐" if g("drv_on") else "가열 꺼짐"
        rpm, fst = g("fan_rpm"), g("fan_state")
        n4 = f"N4 {FAN_STATE.get(int(fst), '?')} {rpm:.0f} rpm" if fst == fst and rpm == rpm else "N4 응답 없음"
        badge.set_text(f"{drv} | 트윈 {name} | 팬 {FAN.get(fan)} (요청 {FAN.get(rec)}) | {n4}\n"
                       f"최종 예상 온도  꺼짐/50%/100%: {g('Tss_off'):.1f} / {g('Tss_50'):.1f} / {g('Tss_100'):.1f} °C")
        sev = g("sev")
        flight.set_visible(sev == sev)                       # older logs have no such column
        if sev == sev:
            txt, fc = SEV.get(int(sev), ("?", "gray"))
            flight.set_text(txt)
            flight.get_bbox_patch().set_facecolor(fc)
        badge.get_bbox_patch().set_facecolor(color if g("drv_on") or h else "gray")
        fig.canvas.draw_idle()

    if args.png:
        while not ser.done:
            time.sleep(0.05)
        update(0)
        plt.tight_layout()
        fig.savefig(args.png, dpi=110)
        stop.set()
        print("saved", args.png)
        return

    _anim = FuncAnimation(fig, update, interval=1000, cache_frame_data=False)
    plt.tight_layout()
    plt.show()
    stop.set()
    if viewer and viewer.poll() is None:
        viewer.terminate()          # closing the graph also closes the 3D window
    ser.close()
    print("saved", out_csv, f"({len(st['rows'])} rows)")


if __name__ == "__main__":
    main()
