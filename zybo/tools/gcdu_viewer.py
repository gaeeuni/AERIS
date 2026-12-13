"""AERIS GCDU viewer - shows the cockpit display frames sent by the Zybo.

Run on the PC that is connected to the Zybo by the Ethernet cable
(PC address 192.168.50.1):

    python gcdu_viewer.py              # live window
    python gcdu_viewer.py --save a.png # save the first complete frame and exit

Packet format (UDP, port 5007, little endian, 16 byte header + up to 1400 bytes):
    u16 magic 0xAE52 | u8 version=1 | u8 format=1 (RGB565) | u32 frame_id
    u16 width | u16 height | u16 chunk_index | u16 chunk_count
"""
import argparse
import socket
import struct
import sys
import threading
import time

import numpy as np
from PIL import Image

PORT = 5007
HDR = struct.Struct("<HBBIHHHH")
MAGIC = 0xAE52


def rgb565_to_image(buf, w, h):
    a = np.frombuffer(buf, dtype="<u2", count=w * h).reshape(h, w)
    r = ((a >> 11) & 31).astype(np.uint8)
    g = ((a >> 5) & 63).astype(np.uint8)
    b = (a & 31).astype(np.uint8)
    rgb = np.stack([(r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2)], axis=-1)
    return Image.fromarray(rgb, "RGB")


class Receiver(threading.Thread):
    def __init__(self, port):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024)
        self.sock.bind(("0.0.0.0", port))
        self.lock = threading.Lock()
        self.latest = None          # (frame_id, Image)
        self.frames = 0
        self.dropped = 0
        self.pkts = 0

    def run(self):
        cur_id, cur_cnt, chunks, size = None, 0, {}, (0, 0)
        while True:
            data, _ = self.sock.recvfrom(2048)
            if len(data) < HDR.size:
                continue
            magic, ver, fmt, fid, w, h, idx, cnt = HDR.unpack_from(data)
            if magic != MAGIC or ver != 1 or fmt != 1:
                continue
            self.pkts += 1
            if fid != cur_id:
                if cur_id is not None and len(chunks) != cur_cnt:
                    self.dropped += 1
                cur_id, cur_cnt, chunks, size = fid, cnt, {}, (w, h)
            chunks[idx] = data[HDR.size:]
            if len(chunks) == cur_cnt:
                buf = b"".join(chunks[i] for i in range(cur_cnt))
                if len(buf) == size[0] * size[1] * 2:
                    img = rgb565_to_image(buf, *size)
                    with self.lock:
                        self.latest = (fid, img)
                        self.frames += 1
                cur_id = None
                chunks = {}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--save", help="save the first complete frame to this PNG and exit")
    args = ap.parse_args()

    rx = Receiver(args.port)
    rx.start()

    if args.save:
        t0 = time.time()
        while time.time() - t0 < 20:
            with rx.lock:
                if rx.latest:
                    rx.latest[1].save(args.save)
                    print("saved", args.save, "frame", rx.latest[0])
                    return 0
            time.sleep(0.05)
        print("no complete frame within 20 s (pkts=%d)" % rx.pkts)
        return 1

    import tkinter as tk
    from PIL import ImageTk

    root = tk.Tk()
    root.title("AERIS GCDU")
    label = tk.Label(root, bg="black")
    label.pack()
    status = tk.Label(root, text="waiting for frames ...", anchor="w")
    status.pack(fill="x")
    state = {"last_id": -1, "t": time.time(), "n": 0, "fps": 0.0}

    def tick():
        with rx.lock:
            item = rx.latest
        if item and item[0] != state["last_id"]:
            state["last_id"] = item[0]
            photo = ImageTk.PhotoImage(item[1])
            label.configure(image=photo)
            label.image = photo
            state["n"] += 1
        now = time.time()
        if now - state["t"] >= 1.0:
            state["fps"] = state["n"] / (now - state["t"])
            state["n"], state["t"] = 0, now
            status.configure(text="frame %d   %.1f fps   packets %d   incomplete frames %d"
                             % (state["last_id"], state["fps"], rx.pkts, rx.dropped))
        root.after(20, tick)

    tick()
    root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
