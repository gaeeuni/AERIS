"""Bit-level Python reference of aeris_cnn_accel (v3) for checking the HLS C simulation.
usage: python cnn_ref.py img1.raw [img2.raw ...]"""
import re, sys
import numpy as np

hdr = open("src/cnn_weights.h", encoding="utf-8").read()
def arr(name, dtype):
    m = re.search(name + r"\[(\d+)\]\s*=\s*\{([^}]*)\}", hdr)
    a = np.array([int(x) for x in m.group(2).replace("\n", " ").split(",") if x.strip()], dtype=dtype)
    assert a.size == int(m.group(1)), name
    return a
def scal(name):
    return np.float32(re.search(r"#define " + name + r" ([0-9.eE+-]+)f", hdr).group(1))

def scal_int(name):
    return re.search(r"#define " + name + r" (\d+)", hdr).group(1)

W = {1: arr("CONV1_W", np.int64).reshape(8, 1, 3, 3), 2: arr("CONV2_W", np.int64).reshape(16, 8, 3, 3),
     3: arr("CONV3_W", np.int64).reshape(32, 16, 3, 3), 4: arr("CONV4_W", np.int64).reshape(32, 32, 3, 3)}
B = {i: arr("CONV%d_B" % i, np.int64) for i in range(1, 5)}
FCW = arr("FC_LINE_W", np.int64).reshape(3, 960)
FCB = arr("FC_LINE_B", np.int64)
INV = scal("FC_LINE_INV_SCALE")

def conv(x, w, b, shift=7):
    oc, ic = w.shape[:2]
    h, wd = x.shape[1:]
    oh, ow = h // 2, wd // 2
    xp = np.zeros((ic, h + 2, wd + 2), np.int64)
    xp[:, 1:h + 1, 1:wd + 1] = x
    out = np.zeros((oc, oh, ow), np.int64) + b[:, None, None]
    for kh in range(3):
        for kw in range(3):
            patch = xp[:, kh:kh + 2 * oh:2, kw:kw + 2 * ow:2]
            out += np.einsum("chw,oc->ohw", patch, w[:, :, kh, kw])
    return np.where(out <= 0, 0, np.minimum(out >> shift, 127))

def run(raw):
    img = np.frombuffer(raw, np.uint8).reshape(360, 640).astype(np.int64)
    crop = img[144:336]                                   # 192 rows
    s = crop.reshape(96, 2, 160, 4).sum(axis=(1, 3))      # 2 rows x 4 cols
    f0 = np.clip((s >> 3) - 128, -128, 127)[None]
    x = f0
    for i in range(1, 5):
        x = conv(x, W[i], B[i], int(scal_int("CONV%d_SHIFT" % i)))
    gap = ((x[:, 0::2, :] + x[:, 1::2, :]) >> 1).reshape(960)   # [c][h][w]
    acc = FCB + FCW @ gap
    lg = acc.astype(np.float32) * INV
    prob = np.float32(1.0) / (np.float32(1.0) + np.exp(-lg[0]).astype(np.float32))
    conf = int(prob * np.float32(100.0))
    det = 1 if conf >= 50 else 0
    lat = int(np.tanh(lg[1]).astype(np.float32) * np.float32(32767.0)) if det else 0
    tilt = int(np.tanh(lg[2]).astype(np.float32) * np.float32(75.0) * np.float32(100.0)) if det else 0
    return det, conf, lat, tilt, lg

if __name__ == "__main__":
    for p in sys.argv[1:]:
        d, c, l, t, lg = run(open(p, "rb").read())
        print("RESULT %s det=%d conf=%d lat=%d tilt=%d  (logits %s)" % (p, d, c, l, t, np.round(lg, 3)))
