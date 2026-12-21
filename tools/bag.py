import sqlite3
import struct


class Cdr:
    def __init__(self, b):
        self.b = b
        self.p = 4

    def al(self, n):
        r = (self.p - 4) % n
        if r:
            self.p += n - r

    def u(self, fmt, n):
        self.al(n)
        v = struct.unpack_from('<' + fmt, self.b, self.p)[0]
        self.p += n
        return v

    def i32(self): return self.u('i', 4)
    def u32(self): return self.u('I', 4)
    def f64(self): return self.u('d', 8)
    def u8(self):
        v = self.b[self.p]; self.p += 1; return v

    def s(self):
        n = self.u32()
        v = self.b[self.p:self.p + n - 1].decode('utf8', 'replace')
        self.p += n
        return v


def header(c):
    return c.i32() + c.u32() * 1e-9, c.s()


def diag(b):
    c = Cdr(b)
    stamp, _ = header(c)
    out = []
    for _ in range(c.u32()):
        lvl = c.u8(); name = c.s(); msg = c.s(); hw = c.s()
        vals = {}
        for _ in range(c.u32()):
            k = c.s(); vals[k] = c.s()
        out.append((name, lvl, msg, vals))
    return stamp, out


def string(b):
    return Cdr(b).s()


def twist(b):
    c = Cdr(b)
    return [c.f64() for _ in range(6)]


def pose(b):
    c = Cdr(b)
    stamp, frame = header(c)
    return stamp, [c.f64() for _ in range(7)]


def rows(db, topic):
    con = sqlite3.connect(db)
    q = ('select m.timestamp, m.data from messages m join topics t on t.id=m.topic_id '
         'where t.name=? order by m.timestamp')
    return list(con.execute(q, (topic,)))
