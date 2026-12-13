"""
Records only the live graph window and the 3D window (nothing else on the screen) side by side into one mp4.
Other windows may cover them, but do not minimise or close them.
Run:   python tools/record_windows.py                  stop: create the file video/STOP (or Ctrl-C)
Speed-up of a finished recording:  python tools/record_windows.py --fast 20 video/rec_....mp4
"""
import argparse
import ctypes as C
import time
from ctypes import wintypes as W
from pathlib import Path

import imageio.v2 as iio
import numpy as np
from PIL import Image, ImageDraw, ImageFont

OUT = Path(__file__).resolve().parent.parent / "video"
SIZE, BAR, SPLIT = (1920, 1080), 40, 1020          # picture, clock bar, width of the graph part
PARTS = (("Figure 1", (0, 0, SPLIT, SIZE[1] - BAR)), ("cooling_twin - 3D thermal twin", (SPLIT, 0, SIZE[0], SIZE[1] - BAR)))
us, gdi = C.windll.user32, C.windll.gdi32
for f, r in ((us.FindWindowW, W.HWND), (us.GetDC, W.HDC), (gdi.CreateCompatibleDC, W.HDC), (gdi.CreateCompatibleBitmap, W.HBITMAP), (gdi.SelectObject, W.HGDIOBJ)):
    f.restype = r
us.FindWindowW.argtypes = [W.LPCWSTR, W.LPCWSTR]
us.GetDC.argtypes = [W.HWND]
us.ReleaseDC.argtypes = [W.HWND, W.HDC]
us.PrintWindow.argtypes = [W.HWND, W.HDC, W.UINT]
us.GetClientRect.argtypes = [W.HWND, C.POINTER(W.RECT)]
us.IsIconic.argtypes = [W.HWND]
us.ShowWindow.argtypes = [W.HWND, C.c_int]
gdi.CreateCompatibleDC.argtypes = [W.HDC]
gdi.CreateCompatibleBitmap.argtypes = [W.HDC, C.c_int, C.c_int]
gdi.SelectObject.argtypes = [W.HDC, W.HGDIOBJ]
gdi.DeleteObject.argtypes = [W.HGDIOBJ]
gdi.DeleteDC.argtypes = [W.HDC]
gdi.GetDIBits.argtypes = [W.HDC, W.HBITMAP, W.UINT, W.UINT, C.c_void_p, C.c_void_p, W.UINT]


def grab(title):
    """picture of one window's content, or None if it is closed or minimised"""
    h = us.FindWindowW(None, title)
    if not h or us.IsIconic(h):
        return None
    r = W.RECT()
    us.GetClientRect(h, C.byref(r))
    w, ht = r.right, r.bottom
    if w < 10 or ht < 10:
        return None
    dc = us.GetDC(h)
    mem = gdi.CreateCompatibleDC(dc)
    bmp = gdi.CreateCompatibleBitmap(dc, w, ht)
    old = gdi.SelectObject(mem, bmp)
    ok = us.PrintWindow(h, mem, 3)                  # client area only, rendered content (also when covered)
    head = (C.c_uint32 * 10)(40, w, (-ht) & 0xFFFFFFFF, 1 | (32 << 16))
    buf = C.create_string_buffer(w * ht * 4)
    gdi.SelectObject(mem, old)
    gdi.GetDIBits(mem, bmp, 0, ht, buf, head, 0)
    gdi.DeleteObject(bmp)
    gdi.DeleteDC(mem)
    us.ReleaseDC(h, dc)
    if not ok:
        return None
    k = min(1.0, us.GetDpiForWindow(h) / us.GetDpiForSystem())      # a window that ignores display scaling draws smaller
    return Image.frombuffer("RGB", (w, ht), buf, "raw", "BGRX", 0, 1).crop((0, 0, int(w * k), int(ht * k)))


def frame(last, font):
    img = Image.new("RGB", SIZE, "white")
    for title, (x0, y0, x1, y1) in PARTS:
        p = grab(title) or last.get(title)
        if p is None:
            continue
        last[title] = p
        k = min((x1 - x0) / p.width, (y1 - y0) / p.height)
        q = p.resize((int(p.width * k), int(p.height * k)), Image.LANCZOS)
        img.paste(q, (x0 + (x1 - x0 - q.width) // 2, y0 + (y1 - y0 - q.height) // 2))
    d = ImageDraw.Draw(img)
    d.rectangle((0, SIZE[1] - BAR, *SIZE), fill="#191919")
    d.text((16, SIZE[1] - BAR + 6), time.strftime("%H:%M:%S") + "    모터 냉각 디지털 트윈: 실시간 그래프와 3D 온도", font=font, fill="white")
    return img


def record(fps):
    us.SetProcessDPIAware()
    OUT.mkdir(exist_ok=True)
    stop = OUT / "STOP"
    stop.unlink(missing_ok=True)
    for title, _ in PARTS:
        h = us.FindWindowW(None, title)
        if h and us.IsIconic(h):
            us.ShowWindow(h, 4)                     # restore without taking the keyboard focus
    font = ImageFont.truetype("malgun.ttf", 20)
    path = OUT / time.strftime("rec_%Y%m%d_%H%M%S.mp4")
    # fragmented mp4: still playable if the recording is cut off
    wr = iio.get_writer(path, fps=fps, codec="libx264", macro_block_size=8, pixelformat="yuv420p",
                        output_params=["-crf", "22", "-preset", "veryfast", "-g", "12", "-movflags", "frag_keyframe+empty_moov"])
    print("recording", path, flush=True)
    last, n, t0 = {}, 0, time.time()
    try:
        while not stop.exists():
            img = np.asarray(frame(last, font))
            due = int((time.time() - t0) * fps) + 1  # repeat a picture when the PC was slow: real-time speed is kept
            while n < due:
                wr.append_data(img)
                n += 1
            time.sleep(max(0.0, t0 + n / fps - time.time()))
    except KeyboardInterrupt:
        pass
    wr.close()
    stop.unlink(missing_ok=True)
    print(f"saved {path}  {n / fps / 60:.1f} min  {path.stat().st_size / 1e6:.1f} MB", flush=True)


def fast(src, k):
    rd = iio.get_reader(src)
    fps = rd.get_meta_data()["fps"]
    step, dst = max(1, round(fps * k / 30)), src.with_name(f"{src.stem}_x{k}.mp4")
    with iio.get_writer(dst, fps=30, codec="libx264", macro_block_size=8, pixelformat="yuv420p") as wr:
        for i, im in enumerate(rd):
            if i % step == 0:
                wr.append_data(im)
    print("saved", dst)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file", nargs="?", type=Path)
    ap.add_argument("--fast", type=int, metavar="K")
    ap.add_argument("--fps", type=int, default=6)
    ap.add_argument("--test", type=Path, help="save one picture and exit")
    a = ap.parse_args()
    if a.test:
        us.SetProcessDPIAware()
        frame({}, ImageFont.truetype("malgun.ttf", 20)).save(a.test)
    elif a.fast:
        fast(a.file, a.fast)
    else:
        record(a.fps)
