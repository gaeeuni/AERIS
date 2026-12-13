"""
Reference receiver / sender for the cooling -> flight message THERM_HEALTH (N3 -> N1 -> N2 -> Zybo), team ICD frame:
COBS( ver type src dst u8*4 | session u32 | seq u16 | tick_ms u32 | len u16 | flags u16 | payload | CRC16 ) 00
For the flight team: shows what arrives, and can pretend to be N3 so the diversion can be built without our boards.

  python therm_health_rx.py COM7            be N1: listen to N3 (3.3 V USB-UART adapter: RX to N3 PB10, TX to N3 PB11, GND)
                                            and ACK events
  python therm_health_rx.py --hex 0A0121... decode one frame (N3 console key 's' prints the last one)
  python therm_health_rx.py COM7 --fake     be N3: play 20 s normal, 10 s warning, then the divert event; shows N1's ACKs
Next hop: --link n1n2 (be N2, or with --fake N1), 230400 baud. N2 -> Zybo uses another envelope (A5 B4, zybo/docs/ICD_r136.md).
"""
import argparse
import struct
import time

SEV = ["INIT", "NORMAL", "WARNING", "LIMIT_REACHED (divert)", "UNKNOWN"]
REASON = ["temperature limit", "cooling failed", "case sensor invalid", "N4 silent", "test injection", "heater cut off"]
N4 = ["INIT", "NORMAL", "DEGRADED", "FAULT", "UNKNOWN"]
HELLO, ACK, HEALTH, NODE_N3 = 0x01, 0x02, 0x21, 4
LINKS = {"n3n1": (4, 2, 115200), "n1n2": (2, 3, 230400)}      # sender, receiver, baud
PAYLOAD = "<IIBHHBhhHB"       # boot event severity reason valid flags case amb age n4_state


SESSION = int(time.time()) & 0xFFFFFFFF         # differs after every start


def crc16(d):
    c = 0xFFFF
    for b in d:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021 if c & 0x8000 else c << 1) & 0xFFFF
    return c


def cobs_encode(d):
    return b"".join(bytes([len(p) + 1]) + p for p in d.split(b"\0")) + b"\0"      # blocks < 254 bytes only


def cobs_decode(d):
    out, i = b"", 0
    while i < len(d):
        n = d[i]
        if n == 0 or i + n > len(d):
            raise ValueError("bad COBS")
        out += d[i + 1:i + n]
        i += n
        if i < len(d) and n < 255:
            out += b"\0"
    return out


def build(typ, src, dst, session, seq, tick, flags, payload):
    h = struct.pack("<4BIHIHH", 1, typ, src, dst, session, seq & 0xFFFF, tick & 0xFFFFFFFF, len(payload), flags) + payload
    return cobs_encode(h + struct.pack("<H", crc16(h)))


def parse(frame):
    """frame without the 00 delimiter -> dict, ValueError if damaged"""
    d = cobs_decode(frame)
    if len(d) < 20 or crc16(d[:-2]) != struct.unpack("<H", d[-2:])[0]:
        raise ValueError("bad CRC or length")
    ver, typ, src, dst, session, seq, tick, ln, flags = struct.unpack("<4BIHIHH", d[:18])
    p = d[18:-2]
    if ver != 1 or ln != len(p):
        raise ValueError("bad version or length")
    r = dict(type=typ, src=src, dst=dst, session=session, seq=seq, tick=tick, flags=flags, payload=p)
    if typ == HEALTH:
        if ln != struct.calcsize(PAYLOAD):
            raise ValueError("bad THERM_HEALTH length")
        keys = ("boot", "event", "severity", "reason", "valid", "th_flags", "case", "amb", "age", "n4")
        r.update(zip(keys, struct.unpack(PAYLOAD, p)))
    return r


def describe(r):
    if r["type"] != HEALTH:
        return f"type 0x{r['type']:02X} from node {r['src']}: {r['payload'].hex()}"
    case = f"{r['case'] / 100:.2f} C" if r["valid"] & 1 else "invalid"
    amb = f"{r['amb'] / 100:.2f} C" if r["valid"] & 2 else "invalid"
    why = ", ".join(t for i, t in enumerate(REASON) if r["reason"] >> i & 1) or "-"
    fl = " ".join(t for i, t in enumerate(("latched", "test", "reset-pending")) if r["th_flags"] >> i & 1) or "-"
    name = lambda t, i: t[i] if i < len(t) else f"?{i}"
    return (f"{name(SEV, r['severity'])} | event {r['event']} | case {case} amb {amb} | N4 {name(N4, r['n4'])} | "
            f"reason: {why} | flags: {fl} | age {r['age']} ms | seq {r['seq']}")


def ack(r, seq, result):
    p = struct.pack("<BIBIB", NODE_N3, r["boot"], HEALTH, r["event"], result)
    return build(ACK, r["dst"], r["src"], SESSION, seq, int(time.monotonic() * 1000), 1, p)


def frames(ser, buf):
    """yield every valid frame received so far; buf is a bytearray kept by the caller"""
    buf += ser.read(ser.in_waiting or 1)
    while 0 in buf:
        i = buf.index(0)
        f = bytes(buf[:i])
        del buf[:i + 1]
        if f:
            try:
                yield parse(f)
            except ValueError as e:
                print("damaged frame:", e)


def listen(ser, me):
    buf, last, acked, n = bytearray(), None, set(), 0
    while True:
        for r in frames(ser, buf):
            if r["dst"] != me:
                print(f"frame for node {r['dst']}, I am {me}: wrong --link?")
                continue
            key = (r["type"], r.get("severity"), r.get("event"), r.get("reason"))
            if key != last or r["seq"] % 50 == 0:
                print(time.strftime("%H:%M:%S"), describe(r))
                last = key
            if r["type"] == HEALTH and r["event"] and r["flags"] & 4:
                k = (r["boot"], r["event"])
                ser.write(ack(r, n, int(k in acked)))
                acked.add(k)
                n += 1


def fake(ser, me, to):
    boot, t0, seq, buf, acked = SESSION, time.monotonic(), 0, bytearray(), False
    while True:
        t = time.monotonic() - t0
        sev, ev, rsn, fl, n4 = (1, 0, 0, 0, 1) if t < 20 else (2, 0, 2, 0, 3) if t < 30 else (3, 1, 2, 1, 3)
        p = struct.pack(PAYLOAD, boot, ev, sev, rsn, 0x1F, fl, int(min(34.5 + 0.02 * t, 38) * 100), 2850, 20, n4)
        ser.write(build(HEALTH, me, to, boot, seq, int(t * 1000), 5 if ev and not acked else 1, p))
        if seq % 10 == 0:
            print(f"{t:5.1f} s  {SEV[sev]}")
        seq += 1
        end = time.monotonic() + 0.1
        while time.monotonic() < end:
            for r in frames(ser, buf):
                if r["type"] == ACK and len(r["payload"]) == 11 and not acked:
                    node, b, typ, e, res = struct.unpack("<BIBIB", r["payload"])
                    acked = (node, b, typ, e) == (NODE_N3, boot, HEALTH, 1) and res < 2
                    print(f"{t:5.1f} s  ACK from node {r['src']}: {'event accepted' if acked else 'WRONG CONTENT ' + r['payload'].hex()}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?")
    ap.add_argument("--hex")
    ap.add_argument("--fake", action="store_true")
    ap.add_argument("--link", choices=LINKS, default="n3n1")
    a = ap.parse_args()
    if a.hex:
        print(describe(parse(bytes.fromhex(a.hex).rstrip(b"\0"))))
    elif a.port:
        import serial
        tx, rx, baud = LINKS[a.link]
        with serial.Serial(a.port, baud, timeout=0.02) as s:
            fake(s, tx, rx) if a.fake else listen(s, rx)
    else:
        ap.print_help()
