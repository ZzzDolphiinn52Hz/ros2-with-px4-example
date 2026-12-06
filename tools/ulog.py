"""Minimal ULog reader (stdlib + numpy) for offline analysis."""
import struct
import numpy as np

BASIC = {
    'int8_t': 'b', 'uint8_t': 'B', 'int16_t': 'h', 'uint16_t': 'H',
    'int32_t': 'i', 'uint32_t': 'I', 'int64_t': 'q', 'uint64_t': 'Q',
    'float': 'f', 'double': 'd', 'bool': '?', 'char': 'c',
}


class ULog:
    def __init__(self, path):
        data = open(path, 'rb').read()
        assert data[:7] == b'ULog\x01\x12\x35', 'not ulog'
        self.start = struct.unpack_from('<Q', data, 8)[0]
        self.formats = {}
        self.subs = {}
        self.raw = {}
        self.params = {}
        self.param_changes = []
        self.logs = []
        self.info = {}
        pos = 16
        n = len(data)
        while pos + 3 <= n:
            size, mtype = struct.unpack_from('<HB', data, pos)
            pos += 3
            payload = data[pos:pos + size]
            pos += size
            t = chr(mtype)
            if t == 'F':
                s = payload.decode('latin1')
                name, fields = s.split(':', 1)
                self.formats[name] = [f.split(' ') for f in fields.split(';') if f]
            elif t == 'A':
                multi, mid = struct.unpack_from('<BH', payload, 0)
                self.subs[mid] = (payload[3:].decode(), multi)
                self.raw.setdefault(mid, [])
            elif t == 'D':
                mid = struct.unpack_from('<H', payload, 0)[0]
                if mid in self.raw:
                    self.raw[mid].append(payload[2:])
            elif t == 'P' or t == 'I':
                kl = payload[0]
                key = payload[1:1 + kl].decode()
                val = payload[1 + kl:]
                typ, name = key.split(' ', 1)
                v = self._basic(typ, val)
                if t == 'P':
                    if name in self.params and self.raw:
                        self.param_changes.append((name, v))
                    self.params[name] = v
                else:
                    self.info[name] = v
            elif t == 'L':
                lvl, ts = struct.unpack_from('<BQ', payload, 0)
                self.logs.append((ts, lvl, payload[9:].decode('utf8', 'replace')))
            elif t == 'C':
                lvl, tag, ts = struct.unpack_from('<BHQ', payload, 0)
                self.logs.append((ts, lvl, payload[11:].decode('utf8', 'replace')))
        self._cache = {}

    def _basic(self, typ, val):
        if typ.startswith('char['):
            return val.decode('latin1')
        if typ in BASIC:
            return struct.unpack('<' + BASIC[typ], val[:struct.calcsize(BASIC[typ])])[0]
        return val

    def _layout(self, fmt, prefix=''):
        out = []  # (name, structchar, count) or nested
        for typ, name in self.formats[fmt]:
            count = 1
            if '[' in typ:
                typ, c = typ[:-1].split('[')
                count = int(c)
            if typ in BASIC:
                out.append((prefix + name, BASIC[typ], count))
            else:
                for i in range(count):
                    nm = prefix + name + (f'[{i}]' if count > 1 else '') + '.'
                    out.extend(self._layout(typ, nm))
        return out

    def topics(self):
        return sorted({(v[0], v[1]) for v in self.subs.values()})

    def get(self, name, multi=0):
        key = (name, multi)
        if key in self._cache:
            return self._cache[key]
        mids = [m for m, v in self.subs.items() if v == key]
        if not mids:
            return None
        layout = self._layout(name)
        fmt = '<' + ''.join(f'{c}{ch}' for _, ch, c in layout)
        sz = struct.calcsize(fmt)
        rows = [r for m in mids for r in self.raw[m]]
        cols = {}
        vals = [struct.unpack(fmt, (r + b'\0' * sz)[:sz]) for r in rows]
        arr = list(zip(*vals)) if vals else []
        i = 0
        for nm, ch, c in layout:
            if nm.startswith('_padding'):
                i += c
                continue
            if c == 1:
                cols[nm] = np.array(arr[i]) if arr else np.array([])
            else:
                for k in range(c):
                    cols[f'{nm}[{k}]'] = np.array(arr[i + k]) if arr else np.array([])
            i += c
        if 'timestamp' in cols:
            order = np.argsort(cols['timestamp'], kind='stable')
            cols = {k: v[order] for k, v in cols.items()}
        self._cache[key] = cols
        return cols
