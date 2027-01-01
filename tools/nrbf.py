"""Minimalny parser .NET BinaryFormatter (MS-NRBF), używany do odczytu plików K-ROSET (.krprj, .khirc)."""
import struct

PRIM = {1: ('<?', 1), 2: ('<B', 1), 3: ('<B', 1), 6: ('<d', 8), 7: ('<h', 2), 8: ('<i', 4), 9: ('<q', 8),
        10: ('<b', 1), 11: ('<f', 4), 12: ('<q', 8), 13: ('<q', 8), 14: ('<H', 2), 15: ('<I', 4), 16: ('<Q', 8)}


class Ref:
    def __init__(self, i): self.id = i
    def __repr__(self): return f'Ref({self.id})'


class Obj:
    def __init__(self, cls, oid): self.cls, self.id, self.f = cls, oid, {}
    def __repr__(self): return f'<{self.cls}#{self.id}>'


class Reader:
    def __init__(self, b):
        self.b, self.p = b, 0
        self.objs, self.classes = {}, {}

    def u8(self):
        v = self.b[self.p]; self.p += 1; return v

    def i32(self):
        v = struct.unpack_from('<i', self.b, self.p)[0]; self.p += 4; return v

    def lps(self):
        n, s = 0, 0
        while True:
            c = self.u8(); n |= (c & 0x7f) << s; s += 7
            if not c & 0x80: break
        v = self.b[self.p:self.p + n].decode('utf-8', 'replace'); self.p += n; return v

    def prim(self, t):
        if t in (5, 18): return self.lps()
        fmt, n = PRIM[t]; v = struct.unpack_from(fmt, self.b, self.p)[0]; self.p += n; return v

    def classinfo(self):
        oid = self.i32(); name = self.lps(); n = self.i32()
        return oid, name, [self.lps() for _ in range(n)]

    def typeinfo(self, n):
        bt = [self.u8() for _ in range(n)]
        add = []
        for t in bt:
            if t in (0, 7): add.append(self.u8())
            elif t == 3: add.append(self.lps())
            elif t == 4: add.append((self.lps(), self.i32()))
            else: add.append(None)
        return list(zip(bt, add))

    def value(self, ti):
        bt, add = ti
        if bt == 0: return self.prim(add)
        return self.record()

    def read_class(self, oid, name, members, types):
        o = Obj(name, oid); self.objs[oid] = o
        for m, t in zip(members, types): o.f[m] = self.value(t)
        return o

    def items(self, n, ti=None):
        arr = []
        while len(arr) < n:
            if ti is not None and ti[0] == 0: arr.append(self.prim(ti[1])); continue
            v = self.record()
            if isinstance(v, tuple) and v and v[0] == 'NULLS': arr += [None] * v[1]
            else: arr.append(v)
        return arr

    def record(self):
        rt = self.u8()
        if rt == 0: self.p += 16; return self.record()
        if rt == 12: self.i32(); self.lps(); return self.record()
        if rt in (4, 5):
            oid, name, mem = self.classinfo(); ty = self.typeinfo(len(mem))
            if rt == 5: self.i32()
            self.classes[oid] = (name, mem, ty)
            return self.read_class(oid, name, mem, ty)
        if rt == 1:
            oid = self.i32(); name, mem, ty = self.classes[self.i32()]
            return self.read_class(oid, name, mem, ty)
        if rt == 6:
            oid = self.i32(); s = self.lps(); self.objs[oid] = s; return s
        if rt == 9: return Ref(self.i32())
        if rt == 10: return None
        if rt == 13: return ('NULLS', self.u8())
        if rt == 14: return ('NULLS', self.i32())
        if rt == 8: return self.prim(self.u8())
        if rt == 15:
            oid = self.i32(); n = self.i32(); t = self.u8()
            arr = [self.prim(t) for _ in range(n)]; self.objs[oid] = arr; return arr
        if rt in (16, 17):
            oid = self.i32(); n = self.i32(); arr = self.items(n); self.objs[oid] = arr; return arr
        if rt == 7:
            oid = self.i32(); at = self.u8(); rank = self.i32()
            lens = [self.i32() for _ in range(rank)]
            if at in (3, 4, 5): [self.i32() for _ in range(rank)]
            ti = self.typeinfo(1)[0]
            n = 1
            for l in lens: n *= l
            arr = self.items(n, ti); self.objs[oid] = arr; return arr
        if rt == 11: return 'END'
        raise ValueError(f'nieznany rekord {rt} @ {self.p - 1}')


def parse(b):
    r = Reader(b)
    root = None
    while r.p < len(b):
        v = r.record()
        if v == 'END': break
        if root is None: root = v
    return root, r.objs


def deref(v, objs):
    while isinstance(v, Ref): v = objs.get(v.id)
    return v
