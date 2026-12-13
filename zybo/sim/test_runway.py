import random, subprocess, os, sys, math
W, H = 640, 360
HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, "sim")
VBIN = os.path.join(os.environ.get("XILINX_VIVADO", r"C:\Xilinx\Vivado\2023.1"), "bin")

def make_frame(off, seed):
    """Synthetic runway: grass/road trapezoid, dashed white centerline, noise,
    isolated bright specks (must be filtered) and one long white bar (> RUN_MAX)."""
    rnd = random.Random(seed)
    img = bytearray(W * H)
    for y in range(H):
        for x in range(W):
            img[y*W+x] = 200 if y < 120 else 60
    for y in range(120, H):
        t = y - 120
        cx = 320 + off * t / 240.0
        hw = 30 + t * 0.9
        lw = 1 + t * 0.05
        dash = ((y // 12) % 2 == 0)
        for x in range(W):
            if abs(x - cx) <= hw:
                v = 90
                if dash and abs(x - cx) <= lw:
                    v = 245
                img[y*W+x] = v
    for i in range(W*H):
        img[i] = max(0, min(255, img[i] + rnd.randint(-8, 8)))
    for _ in range(120):                      # isolated specks
        x = rnd.randrange(W); y = rnd.randrange(120, H)
        img[y*W+x] = 255
    for x in range(500, 600):                 # long bar, 100 px > RUN_MAX(64)
        img[300*W+x] = 250
    return img

def model(img, thr=200, x0=0, x1=W, y0=0, y1=H, split=180, rmin=3, rmax=64):
    top_c = top_s = bot_c = bot_s = 0
    pmin, pmax, psum = 255, 0, 0
    for y in range(H):
        run_len = run_sum = 0
        for x in range(W):
            p = img[y*W+x]
            in_roi = x0 <= x < x1 and y0 <= y < y1
            bright = in_roi and p > thr
            if in_roi:
                pmin = min(pmin, p); pmax = max(pmax, p); psum += p
            if bright:
                run_len += 1; run_sum += x
                commit = (x == W-1)
            else:
                commit = run_len != 0
            if commit and rmin <= run_len <= rmax:
                if y < split: top_c += run_len; top_s += run_sum
                else:         bot_c += run_len; bot_s += run_sum
            if commit or x == W-1:
                run_len = run_sum = 0
    return (top_c, top_s, bot_c, bot_s, pmin, pmax, psum)

def run_sim(stim, nfr, **kw):
    args = [f"--testplusarg \"{k}={v}\"" for k, v in dict(STIM=stim, NFR=nfr, **kw).items()]
    cmd = '"' + os.path.join(VBIN, "xsim.bat") + '" --runall ' + " ".join(args) + ' sim'
    out = subprocess.run(cmd, cwd=SIM, shell=True, capture_output=True, text=True).stdout
    return [l.split() for l in out.splitlines() if l.startswith("RES")], out

def build():
    for c in (f'"{VBIN}\\xvlog.bat" ../runway_core.v ../runway_proc.v ../tb_runway.v',
              f'"{VBIN}\\xelab.bat" tb_runway -s sim -debug off'):
        r = subprocess.run(c, cwd=SIM, shell=True, capture_output=True, text=True)
        if "ERROR" in r.stdout + r.stderr:
            print(r.stdout[-2000:], r.stderr[-1000:]); sys.exit(1)

def write_stim(path, imgs):
    with open(path, "w") as f:
        for im in imgs:
            f.write("\n".join("%02x" % b for b in im) + "\n")

def check(name, rows, expect, status_ok=0b11001, mincnt=16):
    bad = 0
    for k, (row, exp) in enumerate(zip(rows, expect)):
        got = tuple(int(v) for v in (row[2], row[3], row[4], row[5], row[6], row[7], row[8]))
        st, fc = int(row[9]), int(row[10])
        ok = got == exp and (st & 0b100) == 0 and fc == k + 1
        print(f"  [{name}] frame {k}: {'PASS' if ok else 'FAIL'}  top_cnt={got[0]} bot_cnt={got[2]} status=0x{st:x}")
        if not ok:
            print("    got ", got, "\n    want", exp); bad += 1
    return bad

if __name__ == "__main__":
    build()
    offs = [0, 60, -80]
    imgs = [make_frame(o, 100+i) for i, o in enumerate(offs)]
    stim = os.path.join(SIM, "stim.hex"); write_stim(stim, imgs)
    fails = 0
    # 1) default config, no stalls
    rows, out = run_sim("stim.hex", 3, Y0=120)
    fails += check("default", rows, [model(im, y0=120) for im in imgs])
    for k, r in enumerate(rows):
        tc, ts, bc, bs = int(r[2]), int(r[3]), int(r[4]), int(r[5])
        if tc and bc:
            print(f"    frame {k}: top_x={ts/tc:.1f} bot_x={bs/bc:.1f} (road offset param {offs[k]})")
    # 2) tvalid stalls + different threshold/ROI/split/run limits
    kw = dict(GAP=1, THRESH=180, X0=40, X1=600, Y0=130, Y1=350, SPLIT=240, RMIN=4, RMAX=40)
    rows, out = run_sim("stim.hex", 3, **kw)
    fails += check("gap+cfg", rows, [model(im, thr=180, x0=40, x1=600, y0=130, y1=350, split=240, rmin=4, rmax=40) for im in imgs])
    # 3) short frame -> ERR flag set, then normal frame still processed
    rows, out = run_sim("stim.hex", 1, SHORT=1, Y0=120)
    if len(rows) == 2 and (int(rows[0][9]) & 0b100):
        print("  [short] PASS  ERR flag set on short frame")
        e = model(imgs[0], y0=120); g = tuple(int(v) for v in rows[1][2:9])
        ok = g == e; print("  [short] recovery frame:", "PASS" if ok else "FAIL"); fails += (not ok)
    else:
        print("  [short] FAIL", rows); fails += 1
    print("ALL PASS" if fails == 0 else f"{fails} FAILURES")
    sys.exit(1 if fails else 0)
