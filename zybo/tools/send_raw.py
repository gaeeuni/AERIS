import socket, struct, sys, time
# usage: python send_raw.py file.raw [fps] [seconds]  (640x360 mono8 raw, ICD UDP 5005)
img = open(sys.argv[1], "rb").read()
fps = int(sys.argv[2]) if len(sys.argv) > 2 else 10
dur = int(sys.argv[3]) if len(sys.argv) > 3 else 8
W, H, RPP, MAGIC = 640, 360, 2, 0xAE51
assert len(img) == W * H
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
dest = ("192.168.50.2", 5005)
period = 1.0 / fps; gap = period / (H // RPP)
end = time.perf_counter() + dur; fid = 0; t_next = time.perf_counter()
while time.perf_counter() < end:
    t = t_next
    for r in range(0, H, RPP):
        pkt = struct.pack("<HHHHI", MAGIC, fid & 0xFFFF, r, RPP, int(time.time()*1000) & 0xFFFFFFFF) + img[r*W:(r+RPP)*W]
        while time.perf_counter() < t: pass
        s.sendto(pkt, dest); t += gap
    fid += 1; t_next += period
print("sent", fid, "frames")
