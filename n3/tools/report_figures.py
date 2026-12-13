"""
Report graphs and numbers from the recorded heating tests (writes docs/images/*.png, prints the error table).
Run:  python tools/report_figures.py
Forecast check: every 10-minute forecast is compared with the case SENSOR 10 minutes later (31 s mean). Only spans
without a heater or fan change count. 'before/after' feeds the same log through the same model (twin_ref.py, R_ca learning
held below 3 K as on the board); only the
motor heat differs: 2.7 W (first firmware) and 1.9 W (fitted on the 2026-12-06 log, so the 12-12 logs are new data).
"""
import csv
import datetime as dt
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "model"))
import twin_ref as tr  # noqa: E402

OUT = ROOT / "docs" / "images"
LOGS = [("12월 6일", "heat_20261206_161028.csv"), ("12월 12일 오후", "heat_20261212_143142.csv"),
        ("12월 12일 저녁", "heat_20261212_175701.csv")]
SPAN = {"heat_20261212_175701.csv": ("", "18:31:00")}      # a second, separate heating was logged later in this file
BOARD = [("시험 4", "heat_20261212_203746.csv", None), ("시험 5", "heat_20261212_220735.csv", None),
         ("시험 6", "heat_20261212_224025.csv", ("22:59:59", "23:45:17"))]      # accuracy of the board forecasts only
BLUE, ORANGE, AQUA, INK, GREY = "#257de0", "#f47230", "#00b894", "#191919", "#666666"
plt.rcParams.update({"font.family": "Malgun Gothic", "axes.unicode_minus": False, "font.size": 11, "text.color": INK,
                     "axes.edgecolor": "#cccccc", "axes.labelcolor": GREY, "xtick.color": GREY, "ytick.color": GREY,
                     "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.color": "#ebebeb"})


def load(name, span=None):
    span = span or SPAN.get(name, ("", "~"))
    num = lambda v: float(v) if v not in (None, "", "nan") else np.nan
    rows = []
    for r in csv.DictReader(open(ROOT / "data" / name, encoding="utf-8")):
        if r.get("pc_time") and span[0] <= r["pc_time"][11:] <= span[1]:
            d = {k: num(v) for k, v in r.items() if k not in ("pc_time", None)}
            d["w"], d["hms"] = dt.datetime.fromisoformat(r["pc_time"]).timestamp(), r["pc_time"][11:]
            rows.append(d)
    z = np.array([r["T_case"] for r in rows])
    for i, r in enumerate(rows):
        r["ref"] = np.nanmean(z[max(0, i - 15):i + 16])
    return rows


def replay(rows, heat_w):
    tw, out = tr.Twin(), []
    for i, r in enumerate(rows):
        step = 1.0 if i == 0 else min(max(r["w"] - rows[i - 1]["w"], 0.2), 5.0)
        tw.hold = not (tw.x is not None and tw.x[1] - r["T_amb"] >= 3.0)     # RCA_MIN_DT_K in app.c
        o = tw.step(step, heat_w if r["drv_on"] else 0.0, r["T_amb"], r["T_case"], int(r["fan"]))
        out.append(o["tc_pred"] if o else [np.nan] * 3)
    return out


def hits(rows, pred, fan):
    """[(index of the forecast, index 600 s later)] while heating with this fan mode, nothing switched in between"""
    at = {round(r["w"]): i for i, r in enumerate(rows)}
    chg = [0]
    for i in range(1, len(rows)):
        a, b = rows[i], rows[i - 1]
        chg.append(i if (a["drv_on"], a["fan"]) != (b["drv_on"], b["fan"]) else chg[-1])
    out = []
    for i, r in enumerate(rows):
        j = at.get(round(r["w"]) + 600)
        if j is not None and r["drv_on"] and r["fan"] == fan and chg[j] <= i and pred[i][fan] == pred[i][fan]:
            out.append((i, j))
    return out


def err(rows, pred, fan):
    h = hits(rows, pred, fan)
    e = np.array([pred[i][fan] - rows[j]["ref"] for i, j in h])
    keep = np.array([rows[i]["ref"] - rows[j]["ref"] for i, j in h])
    return (len(e), e.mean(), abs(e).mean(), abs(e).max(), abs(keep).mean()) if len(e) >= 30 else None


def fig_calibration(data):
    fig, ax = plt.subplots(1, 3, figsize=(13, 4.6), sharey=True, layout="constrained")
    for a, (name, rows, old, new) in zip(ax, data):
        h = hits(rows, new, 0)
        t0 = rows[h[0][0]]["w"]
        x = [(rows[j]["w"] - t0) / 60 for _, j in h]
        a.plot(x, [old[i][0] for i, _ in h], color=ORANGE, lw=2, label="보정 전 예측 (발열 2.7 W)")
        a.plot(x, [new[i][0] for i, _ in h], color=BLUE, lw=2, label="보정 후 예측 (발열 1.9 W)")
        a.plot(x, [rows[j]["ref"] for _, j in h], color=INK, lw=2.6, label="실제 (케이스 센서)")
        a.set_title(f"{name}\n평균 오차 {err(rows, old, 0)[2]:.1f} → {err(rows, new, 0)[2]:.1f} °C", fontsize=12, loc="left")
        a.set_xlabel("가열 시작 후 시간 [분]")
    ax[2].annotate("센서를 다시\n눌러 붙임", (13.7, 33.0), (14.6, 31.5), fontsize=10, color=GREY, arrowprops={"arrowstyle": "-", "color": GREY})
    ax[0].set_ylabel("케이스 온도 [°C]")
    fig.suptitle("10분 전에 예측한 온도와 실제 온도 (팬 꺼짐)", fontsize=14, x=0.01, ha="left", weight="bold")
    fig.legend(*ax[0].get_legend_handles_labels(), loc="outside lower center", ncols=3, frameon=False)
    fig.savefig(OUT / "forecast_error.png", dpi=170)


def fig_scenario(rows):
    rows = [r for r in rows if "18:19:00" <= r["hms"] <= "18:30:22"]
    t0 = next(r["w"] for r in rows if r["fan_rpm"] > 0)
    x = np.array([(r["w"] - t0) / 60 for r in rows])
    sev = np.array([r["sev"] for r in rows])
    fig, ax = plt.subplots(3, 1, figsize=(12, 7.6), sharex=True, height_ratios=[3, 1.5, 0.75], layout="constrained")
    ax[0].plot(x, [r["T_case"] for r in rows], color="#9dc8f7", lw=1, label="센서")
    ax[0].plot(x, [r["Tc_est"] for r in rows], color=BLUE, lw=2.4, label="트윈이 정리한 값")
    ax[0].axhline(35, color=GREY, lw=1, ls="--")
    ax[0].text(3.6, 35.04, "팬 켜는 온도 35 °C", ha="center", va="bottom", color=GREY, fontsize=10)
    ax[0].set_ylabel("케이스 온도 [°C]")
    ax[0].legend(frameon=False, loc="lower left", ncols=2)
    ax[0].set_ylim(31.4, 36)
    rpm = np.array([r["fan_rpm"] for r in rows])
    ax[1].plot(x, rpm, color=BLUE, lw=2)
    gap = np.where(np.isnan(rpm))[0]
    ax[1].text(x[gap].mean(), 120, "응답 없음", ha="center", color=GREY, fontsize=10)
    ax[1].set_ylabel("팬 회전수 [rpm]")
    ax[1].set_ylim(0, 1150)
    style = {1: ("정상", "#0aac23"), 2: ("경고", "#fbb315"), 3: ("회항 요청", "#dc3c3d"), 4: ("알 수 없음", "#9c9c9c")}
    i = 0
    while i < len(x):
        j = i
        while j + 1 < len(x) and sev[j + 1] == sev[i]:
            j += 1
        a, b = x[i], x[min(j + 1, len(x) - 1)]
        name, col = style[int(sev[i])]
        ax[2].axvspan(a, b, color=col, lw=0)
        if b - a > 0.6:
            ax[2].text((a + b) / 2, 0.5, name, ha="center", va="center", color=INK if sev[i] == 2 else "white", weight="bold", fontsize=10)
        i = j + 1
    ax[2].set_yticks([])
    ax[2].grid(False)
    ax[2].set_ylabel("비행 상태", rotation=90)
    ax[2].set_xlabel("팬이 처음 켜진 뒤 시간 [분]      (초록: 정상, 노랑: 경고, 빨강: 회항 요청, 회색: 알 수 없음)")
    for hms, txt in (("18:21:29", "팬 자동 켜짐"), ("18:27:27", "x: 팬 고장"), ("18:28:51", "c: 복구"), ("18:28:57", "v: N4 무응답"), ("18:30:11", "c: 복구")):
        u = (next(r["w"] for r in rows if r["hms"] == hms) - t0) / 60
        for a in ax[:2]:
            a.axvline(u, color=GREY, lw=1, ls=":")
        ax[0].text(u + 0.04 if txt[0] != "c" else u - 0.04, 35.95 if txt[0] != "c" else 35.55, txt, va="top", ha="left" if txt[0] != "c" else "right", fontsize=10)
    fig.suptitle("정상 냉각과 냉각 고장 → 회항 요청 (2026-12-12 저녁, 실제 가열)", fontsize=14, x=0.01, ha="left", weight="bold")
    fig.savefig(OUT / "normal_and_fault.png", dpi=170)


def fig_fast_divert(rows):
    """2026-12-13: first heating run with the 10 s rule"""
    rows = [r for r in rows if "00:17:00" <= r["hms"] <= "00:31:20"]
    at = lambda hms: next(r["w"] for r in rows if r["hms"] == hms)
    t0 = at("00:22:52")
    x = np.array([(r["w"] - t0) / 60 for r in rows])
    fig, ax = plt.subplots(2, 1, figsize=(12, 6.4), sharex=True, height_ratios=[2.6, 1], layout="constrained")
    ax[0].plot(x, [r["T_case"] for r in rows], color="#9dc8f7", lw=1, label="센서")
    ax[0].plot(x, [r["Tc_est"] for r in rows], color=BLUE, lw=2.4, label="트윈이 정리한 값")
    ax[0].axhline(35, color=GREY, lw=1, ls="--")
    ax[0].text(x[0], 35.06, "팬 켜는 온도 35 °C", va="bottom", color=GREY, fontsize=10)
    ax[0].set_ylabel("케이스 온도 [°C]")
    ax[0].set_ylim(31.5, 39.2)
    ax[0].legend(frameon=False, loc="lower right", ncols=2)
    ax[1].plot(x, [r["fan_rpm"] for r in rows], color=BLUE, lw=2)
    ax[1].set_ylabel("팬 회전수 [rpm]")
    ax[1].set_xlabel("팬이 멈춘 뒤 시간 [분]")
    divert = (next(r["w"] for r in rows if r["event"] == 6) - t0) / 60
    for a in ax:
        a.axvline((at("00:20:35") - t0) / 60, color=GREY, lw=1, ls=":")
        a.axvline(0, color=GREY, lw=1, ls=":")
        a.axvspan(divert, x[-1], color="#dc3c3d", alpha=0.08, lw=0)
    ax[0].text((at("00:20:35") - t0) / 60 - 0.08, 38.9, "팬 자동 켜짐", va="top", ha="right", fontsize=10)
    ax[0].text(-0.08, 38.9, "팬 멈춤", va="top", ha="right", fontsize=10)
    ax[0].text(divert + 0.1, 38.9, f"{divert * 60:.0f}초 뒤 회항 요청 (심각도 3)", va="top", color="#b02020", weight="bold", fontsize=11)
    fig.suptitle("팬이 멈추면 10초 안에 회항 요청 (2026-12-13, 실제 가열)", fontsize=14, x=0.01, ha="left", weight="bold")
    fig.savefig(OUT / "fast_divert.png", dpi=150)


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    data = []
    for name, f in LOGS:
        rows = load(f)
        old, new = replay(rows, 2.7), replay(rows, 1.9)
        data.append((name, rows, old, new))
        board = [[r["Tc10_off"], r["Tc10_50"], r["Tc10_100"]] for r in rows]
        for fan in (0, 1):
            for label, p in (("board", board), ("2.7 W", old), ("1.9 W", new)):
                e = err(rows, p, fan)
                if e:
                    print(f"{name} fan {fan} {label:6} n {e[0]:4d}  mean {e[1]:+.2f}  MAE {e[2]:.2f}  max {e[3]:.2f}  (no change assumed: {e[4]:.2f})")
    for name, f, span in BOARD:
        rows = load(f, span)
        e = err(rows, [[r["Tc10_off"], r["Tc10_50"], r["Tc10_100"]] for r in rows], 0)
        print(f"{name} fan 0 board  n {e[0]:4d}  mean {e[1]:+.2f}  MAE {e[2]:.2f}  max {e[3]:.2f}  (no change assumed: {e[4]:.2f})")
    fig_calibration(data)
    fig_scenario(data[2][1])
    fig_fast_divert(load("heat_20261213_000513.csv"))
