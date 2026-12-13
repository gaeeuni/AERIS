"""
Data sources for the 3D twin viewer: CSV replay, live serial port, UDP listener, synthetic demo.

Usage (self test, parses a logger CSV and prints a summary):
    python data_sources.py ../data/heat_20261213_000513.csv

Line format = N3 (TMU) firmware CSV stream:
    header  : t_s,T_case,T_case2,T_amb,I_A,drv_on,adc_case,Tw_est,Tc_est,R_ca,R_ca_sd,P_W,fan,
              Tc10_off,Tc10_50,Tc10_100,Tss_off,Tss_50,Tss_100,fan_rec,health,rej,R_ca_now,fan_rpm,fan_state
              (the last three were appended later; rows/logs from older firmware are padded with nan)
    '#...'  : text message from the board
    others  : comma separated numbers (nan allowed)
CSV files written by tools/serial_logger.py have two extra leading columns (pc_time,t_rel_s);
rows forwarded by UDP may be either form - both are accepted.
"""
from __future__ import annotations

import csv
import math
import socket
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np

FW_HEADER = ("t_s,T_case,T_case2,T_amb,I_A,drv_on,adc_case,Tw_est,Tc_est,R_ca,R_ca_sd,P_W,fan,"
             "Tc10_off,Tc10_50,Tc10_100,Tss_off,Tss_50,Tss_100,fan_rec,health,rej,R_ca_now,fan_rpm,fan_state,"
             "sev,event").split(",")
OPTIONAL_TAIL = ("R_ca_now", "fan_rpm", "fan_state", "sev", "event")   # columns appended in later firmware versions (missing -> nan)


def _pad(parts: list, header: list) -> list | None:
    """Return parts padded to len(header) if only optional trailing columns are missing.
    Extra columns of a newer firmware are ignored."""
    miss = len(header) - len(parts)
    if miss <= 0:
        return parts[:len(header)]
    if 0 < miss <= len(OPTIONAL_TAIL) and all(h in OPTIONAL_TAIL for h in header[len(parts):]):
        return parts + ["nan"] * miss
    return None


def _f(s: str) -> float:
    try:
        return float(s)
    except (TypeError, ValueError):
        return math.nan


class LineParser:
    """Turns raw text lines into frame dicts {column: float}; keeps the last '#' message."""

    def __init__(self):
        self.header = list(FW_HEADER)
        self.last_message = ""
        self.t0 = None          # board time of the first frame (live t_rel)

    def feed(self, line: str) -> dict | None:
        line = line.strip()
        if not line:
            return None
        if line.startswith("#"):
            self.last_message = line
            return None
        parts = [p.strip() for p in line.split(",")]
        if parts[0] in ("t_s", "pc_time"):
            self.header = parts[2:] if parts[0] == "pc_time" else parts
            return None
        if len(parts) > 2 and not _is_number(parts[0]) and _is_number(parts[1]):
            parts = parts[2:]   # logger row: pc_time,t_rel_s,<firmware row>
        parts = _pad(parts, self.header) if parts and _is_number(parts[0]) else None
        if parts is None:
            return None
        fr = {k: _f(v) for k, v in zip(self.header, parts)}
        if self.t0 is None or fr["t_s"] < self.t0_last - 0.5:   # first frame or board reset
            self.t0 = fr["t_s"]
        self.t0_last = fr["t_s"]
        fr["t_rel"] = fr["t_s"] - self.t0
        return fr

    t0_last = math.inf


def _is_number(s: str) -> bool:
    return not math.isnan(_f(s)) or s.lower() == "nan"


class ReplaySource:
    """Whole logger CSV in memory; frame_at(t) returns the last row with t_rel <= t."""

    live = False

    def __init__(self, path: Path | str):
        self.path = Path(path)
        with open(self.path, newline="", encoding="utf-8", errors="ignore") as f:
            rows = list(csv.reader(f))
        head = rows[0]
        if "Tw_est" not in head:
            raise ValueError(f"{self.path.name}: not a twin-format log (no Tw_est column)")
        self.frames = []
        for r in rows[1:]:
            if r and r[0] == head[0]:
                continue        # skip repeated header lines
            r = _pad(r, head)   # old firmware rows lack the newer columns
            if r is None:
                continue        # truncated rows
            self.frames.append({k: _f(v) for k, v in zip(head, r)})
        if not self.frames:
            raise ValueError(f"{self.path.name}: no data rows")
        key = "t_rel_s" if "t_rel_s" in head else "t_s"
        raw = np.array([fr[key] for fr in self.frames], float)
        # the logger restarts t_rel_s when the board time restarts ('r' key / board reset):
        # unroll it into one monotonic replay time axis (segments are appended back to back)
        self.times = raw.copy()
        offset, self.restarts = 0.0, 0
        for i in range(1, len(raw)):
            if raw[i] < raw[i - 1] - 0.5:
                offset = self.times[i - 1] + 1.0 - raw[i]
                self.restarts += 1
            self.times[i] = raw[i] + offset
        self.times -= self.times[0]
        for fr, t in zip(self.frames, self.times):
            fr["t_rel"] = float(t)
        self.t_min, self.t_max = float(self.times[0]), float(self.times[-1])
        self.last_message = f"replay {self.path.name}  ({len(self.frames)} rows" + (
            f", {self.restarts} time restart(s) unrolled)" if self.restarts else ")")

    def frame_at(self, t: float) -> dict:
        i = int(np.searchsorted(self.times, t, side="right")) - 1
        return self.frames[max(0, min(i, len(self.frames) - 1))]


class _LiveSource:
    """Common part of serial/UDP sources: a reader thread fills a queue of frames."""

    live = True

    def __init__(self):
        self.parser = LineParser()
        self.queue: deque = deque(maxlen=10000)
        self.latest: dict | None = None
        self.stop = threading.Event()
        self.status = "waiting for data"

    @property
    def last_message(self) -> str:
        return self.parser.last_message or self.status

    def _push_line(self, line: str):
        fr = self.parser.feed(line)
        if fr is not None:
            self.queue.append(fr)

    def poll(self) -> dict | None:
        """Drain the queue; returns the newest frame (or the previous one if nothing new)."""
        while self.queue:
            self.latest = self.queue.popleft()
        return self.latest

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()
        return self

    def close(self):
        self.stop.set()


class SerialSource(_LiveSource):
    """Reads the firmware stream directly from the ST-Link virtual COM port (exclusive access:
    cannot run together with tools/serial_logger.py - use --udp for that)."""

    def __init__(self, port: str, baud: int = 115200):
        super().__init__()
        self.port, self.baud = port, baud

    def _run(self):
        import serial  # pyserial

        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.5)
        except Exception as e:  # noqa: BLE001
            self.status = f"# cannot open {self.port}: {e}"
            return
        self.status = f"serial {self.port} @ {self.baud}"
        try:
            ser.write(b"s")         # ask the board for a status line (same as serial_logger.py)
        except Exception:  # noqa: BLE001
            pass
        with ser:
            while not self.stop.is_set():
                raw = ser.readline()
                if raw:
                    self._push_line(raw.decode("utf-8", errors="ignore"))


class UdpSource(_LiveSource):
    """Listens for text datagrams (one or more lines each) on host:port."""

    def __init__(self, port: int, host: str = "127.0.0.1"):
        super().__init__()
        self.host, self.port = host, port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((host, port))
        self.sock.settimeout(0.5)
        self.status = f"UDP {host}:{port} - waiting for data"

    def _run(self):
        while not self.stop.is_set():
            try:
                data, _ = self.sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            for line in data.decode("utf-8", errors="ignore").splitlines():
                self._push_line(line)
        self.sock.close()


class SyntheticSource:
    """Offline demo: 2-node twin (Icepak-fitted parameters) heated at P_W, fan switched mid-run.
    Produces frames with the same columns as the firmware so every HUD element is exercised."""

    live = False

    def __init__(self, duration: float = 3600.0, p_w: float = 2.7, t_amb: float = 22.0,
                 fan_on_at: float = 2400.0, fan_mode: int = 2):
        r_wc, c_w, c_c, r_ca0 = 1.376, 23.4, 100.6, 8.63   # app.c TWIN_PARAMS (linear demo, n ignored)
        gain = [1.0, 1.8, 2.8]
        dt = 1.0
        tw = tc = t_amb
        self.frames, ts = [], np.arange(0, duration + dt, dt)

        def predict(tw0, tc0, fan, horizon=600.0):
            r = r_ca0 / gain[fan]
            a, b = tw0, tc0
            for _ in range(int(horizon / 10)):
                q_wc = (a - b) / r_wc
                a += 10 * (p_w - q_wc) / c_w
                b += 10 * (q_wc - (b - t_amb) / r) / c_c
            return b, t_amb + p_w * r

        rng = np.random.default_rng(0)
        for t in ts:
            fan = fan_mode if t >= fan_on_at else 0
            r_ca = r_ca0 / gain[fan]
            q_wc = (tw - tc) / r_wc
            tw += dt * (p_w - q_wc) / c_w
            tc += dt * (q_wc - (tc - t_amb) / r_ca) / c_c
            pred = [predict(tw, tc, f) for f in range(3)]
            health = 2 if tw > 75 else 1 if tw > 60 else 0
            rec = 0 if pred[0][1] < 50 else 1 if pred[1][1] < 50 else 2
            self.frames.append({
                "t_rel": float(t), "t_s": float(t), "T_case": tc + rng.normal(0, 0.05),
                "T_case2": math.nan, "T_amb": t_amb, "I_A": 0.7, "drv_on": 1.0,
                "Tw_est": tw, "Tc_est": tc, "R_ca": r_ca, "R_ca_sd": 0.3, "P_W": p_w,
                "fan": float(fan), "Tc10_off": pred[0][0], "Tc10_50": pred[1][0],
                "Tc10_100": pred[2][0], "Tss_off": pred[0][1], "Tss_50": pred[1][1],
                "Tss_100": pred[2][1], "fan_rec": float(rec), "health": float(health), "rej": 0.0,
                "R_ca_now": r_ca})
        self.times = ts.astype(float)
        self.t_min, self.t_max = 0.0, float(ts[-1])
        self.last_message = f"synthetic demo: {p_w} W, fan mode {fan_mode} from t={fan_on_at:.0f}s"

    frame_at = ReplaySource.frame_at


if __name__ == "__main__":
    import sys

    src = ReplaySource(sys.argv[1])
    print(src.path.name, len(src.frames), "frames, t =", src.t_min, "..", src.t_max)
    fr = src.frame_at(src.t_max / 2)
    print({k: fr[k] for k in ("t_rel", "T_case", "Tc_est", "Tw_est", "R_ca", "P_W", "fan")})
    p = LineParser()
    for ln in ["# hello", ",".join(FW_HEADER), "60.0,30.52,nan,24.94,nan,0,1802,30.91,30.52,"
               "10.907,3.267,0.00,0,28.51,27.41,26.51,24.94,24.94,24.94,0,0,0"]:
        out = p.feed(ln)
    print("parser:", p.last_message, out["t_s"], out["Tw_est"], out["t_rel"])
