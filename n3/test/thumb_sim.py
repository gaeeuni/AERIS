"""thumb_sim.py - tiny Cortex-M0 (Thumb) simulator that runs the link test ELF on a PC without a host C compiler.
Usage: python thumb_sim.py test_link.elf     SVC 0 = write(r0 ptr, r1 len), SVC 1 = exit(r0)"""
import struct
import sys

M = 0xFFFFFFFF


class Cpu:
    def __init__(self, elf):
        self.mem = bytearray(0x40000)               # flat RAM at 0
        d = open(elf, "rb").read()
        entry, phoff = struct.unpack_from("<II", d, 24)
        phsz, phn = struct.unpack_from("<HH", d, 42)
        for i in range(phn):
            t, off, va, _, fs, _, _, _ = struct.unpack_from("<8I", d, phoff + i * phsz)
            if t == 1:
                self.mem[va:va + fs] = d[off:off + fs]
        self.r = [0] * 16
        self.r[13], self.r[15] = len(self.mem) - 16, entry & ~1
        self.n = self.z = self.c = self.v = 0
        self.code = None

    def ld(self, a, s):
        if a % s or a + s > len(self.mem):
            raise RuntimeError(f"bad read {a:#x} size {s} pc {self.r[15]:#x}")
        return int.from_bytes(self.mem[a:a + s], "little")

    def st(self, a, s, v):
        if a % s or a + s > len(self.mem) or a < 0x8000:
            raise RuntimeError(f"bad write {a:#x} size {s} pc {self.r[15]:#x}")
        self.mem[a:a + s] = (v & ((1 << 8 * s) - 1)).to_bytes(s, "little")

    def nz(self, v):
        v &= M
        self.n, self.z = v >> 31, int(v == 0)
        return v

    def add(self, a, b, c=0):
        t = a + b + c
        r = t & M
        self.c, self.v = t >> 32, ((a ^ r) & (b ^ r)) >> 31
        return self.nz(r)

    def sub(self, a, b):
        return self.add(a, ~b & M, 1)

    def shift(self, op, v, n):                      # 0 LSL 1 LSR 2 ASR 3 ROR, n > 0
        if op == 0:
            t = v << n if n < 64 else 0
            self.c = (t >> 32) & 1
        elif op == 1:
            self.c, t = (v >> (n - 1)) & 1, v >> n
        elif op == 2:
            s = v - (v >> 31 << 32)
            self.c, t = (s >> min(n - 1, 63)) & 1, s >> min(n, 63)
        else:
            k = n % 32
            t = (v >> k | v << (32 - k)) & M if k else v
            self.c = (t >> 31) & 1
        return self.nz(t)

    def cond(self, c):
        n, z, cy, v = self.n, self.z, self.c, self.v
        x = [z, cy, n, v, cy and not z, n == v, n == v and not z, 1][c >> 1]
        return bool(x) ^ bool(c & 1)

    def step(self):
        r, pc = self.r, self.r[15]
        i = self.ld(pc, 2)
        nxt, p4 = pc + 2, pc + 4
        top, a, b, d = i >> 11, (i >> 6) & 31, (i >> 3) & 7, i & 7
        rd8, im8 = (i >> 8) & 7, i & 255
        sx = lambda v, w: v - ((v >> (w - 1)) << w)
        if top < 3:
            r[d] = self.nz(r[b]) if top == 0 and a == 0 else self.shift(top, r[b], a or 32)
        elif top == 3:
            x = a & 7 if a & 16 else r[a & 7]
            r[d] = self.sub(r[b], x) if a & 8 else self.add(r[b], x)
        elif top == 4:
            r[rd8] = self.nz(im8)
        elif top == 5:
            self.sub(r[rd8], im8)
        elif top == 6:
            r[rd8] = self.add(r[rd8], im8)
        elif top == 7:
            r[rd8] = self.sub(r[rd8], im8)
        elif i >> 10 == 16:
            op, x, y = (i >> 6) & 15, r[d], r[b]
            if op == 0: r[d] = self.nz(x & y)
            elif op == 1: r[d] = self.nz(x ^ y)
            elif op in (2, 3, 4, 7):
                n = y & 255
                r[d] = self.shift({2: 0, 3: 1, 4: 2, 7: 3}[op], x, n) if n else self.nz(x)
            elif op == 5: r[d] = self.add(x, y, self.c)
            elif op == 6: r[d] = self.add(x, ~y & M, self.c)
            elif op == 8: self.nz(x & y)
            elif op == 9: r[d] = self.sub(0, y)
            elif op == 10: self.sub(x, y)
            elif op == 11: self.add(x, y)
            elif op == 12: r[d] = self.nz(x | y)
            elif op == 13: r[d] = self.nz(x * y)
            elif op == 14: r[d] = self.nz(x & ~y)
            else: r[d] = self.nz(~y)
        elif i >> 10 == 17:
            op, m, dn = (i >> 8) & 3, (i >> 3) & 15, (i >> 4) & 8 | d
            val = lambda k: p4 if k == 15 else r[k]
            if op == 1:
                self.sub(val(dn), val(m))
            elif op == 3:
                t = val(m)
                if i & 0x80:
                    r[14] = nxt | 1
                nxt = t & ~1
            else:
                t = (val(dn) + val(m)) & M if op == 0 else val(m)
                if dn == 15: nxt = t & ~1
                else: r[dn] = t
        elif top == 9:
            r[rd8] = self.ld((p4 & ~3) + im8 * 4, 4)
        elif i >> 12 == 5:
            op, ad = (i >> 9) & 7, (r[b] + r[(i >> 6) & 7]) & M
            if op < 3: self.st(ad, (4, 2, 1)[op], r[d])
            else:
                s = {3: 1, 4: 4, 5: 2, 6: 1, 7: 2}[op]
                v = self.ld(ad, s)
                r[d] = sx(v, 8 * s) & M if op in (3, 7) else v
        elif 12 <= top <= 17:
            s = (4, 4, 1, 1, 2, 2)[top - 12]
            ad = (r[b] + a * s) & M
            if top & 1: r[d] = self.ld(ad, s)
            else: self.st(ad, s, r[d])
        elif top == 18: self.st(r[13] + im8 * 4, 4, r[rd8])
        elif top == 19: r[rd8] = self.ld(r[13] + im8 * 4, 4)
        elif top == 20: r[rd8] = (p4 & ~3) + im8 * 4
        elif top == 21: r[rd8] = r[13] + im8 * 4
        elif i >> 8 == 0xB0:
            r[13] += (-1 if i & 0x80 else 1) * (i & 127) * 4
        elif i >> 8 == 0xB2:
            w, u = ((16, 0), (8, 0), (16, 1), (8, 1))[(i >> 6) & 3]
            v = r[b] & ((1 << w) - 1)
            r[d] = v if u else sx(v, w) & M
        elif i >> 9 in (0x5A, 0x5E):
            regs = [k for k in range(8) if i >> k & 1]
            if i >> 11 & 1:
                for k in regs + ([15] if i & 256 else []):
                    v = self.ld(r[13], 4)
                    r[13] += 4
                    if k == 15: nxt = v & ~1
                    else: r[k] = v
            else:
                regs += [14] if i & 256 else []
                r[13] -= 4 * len(regs)
                for j, k in enumerate(regs):
                    self.st(r[13] + 4 * j, 4, r[k])
        elif i >> 8 == 0xBA:
            s = r[b].to_bytes(4, "little")
            o = {0: (3, 2, 1, 0), 1: (1, 0, 3, 2)}[(i >> 6) & 3]
            r[d] = int.from_bytes(bytes(s[k] for k in o), "little")
        elif i == 0xBF00 or i >> 4 == 0xB66 or i >> 4 == 0xB67:
            pass
        elif top in (24, 25):
            ad = r[rd8]
            regs = [k for k in range(8) if i >> k & 1]
            vals = [self.ld(ad + 4 * j, 4) for j in range(len(regs))] if top == 25 else None
            r[rd8] = ad + 4 * len(regs) if top == 24 or rd8 not in regs else r[rd8]
            for j, k in enumerate(regs):
                if top == 25: r[k] = vals[j]
                else: self.st(ad + 4 * j, 4, ad if k == rd8 else r[k])
        elif i >> 8 == 0xDF:
            if im8 == 0:
                sys.stdout.write(self.mem[r[0]:r[0] + r[1]].decode())
            else:
                self.code = r[0]
        elif i >> 12 == 13 and (i >> 8) & 15 < 14:
            if self.cond((i >> 8) & 15): nxt = p4 + sx(im8, 8) * 2
        elif top == 28:
            nxt = p4 + sx(i & 0x7FF, 11) * 2
        elif top == 30 and self.ld(pc + 2, 2) >> 14 == 3:      # BL
            h = self.ld(pc + 2, 2)
            s, j1, j2 = i >> 10 & 1, h >> 13 & 1, h >> 11 & 1
            off = (s << 24) | ((1 ^ j1 ^ s) << 23) | ((1 ^ j2 ^ s) << 22) | ((i & 1023) << 12) | ((h & 2047) << 1)
            r[14], nxt = (pc + 4) | 1, p4 + sx(off, 25)
        else:
            raise RuntimeError(f"unsupported instruction {i:#06x} at {pc:#x}")
        r[15] = nxt & M


cpu = Cpu(sys.argv[1])
count = 0
while cpu.code is None:
    cpu.step()
    count += 1
    if count > 50_000_000:
        sys.exit("simulator: too many instructions (endless loop?)")
print(f"({count} instructions, exit {cpu.code})")
sys.exit(cpu.code)
