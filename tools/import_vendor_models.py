"""Import modeli robotów z zainstalowanych / rozpakowanych programów producentów.

  python tools/import_vendor_models.py melfa  <katalog RT ToolBox2>            np. E:\\Mitsubishi
  python tools/import_vendor_models.py kroset <files.tsv> <katalog z plikami>  (pliki wypakowane z Data1.cab)

files.tsv (klucz <TAB> ścieżka <TAB> rozmiar) to tabela File z K-ROSET.msi. Wymaga numpy, a dla K-ROSET też olefile.

Łańcuch osi producenta (punkt + kierunek każdej osi w pozie zerowej) jest zamieniany na standardową tablicę DH.
Kąt q = 0 i zwrot dodatni każdej osi są takie jak u producenta. Każdy model jest sprawdzany: kinematyka
z tablicy DH musi zgadzać się z łańcuchem producenta na losowych pozach.
"""
import collections, os, re, shutil, struct, sys
import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'models')
EX, EY, EZ = np.eye(3)


# ------------------------------------------------------------------ geometria
def rot(u, th):
    K = np.array([[0, -u[2], u[1]], [u[2], 0, -u[0]], [-u[1], u[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def H(R=np.eye(3), t=(0, 0, 0)):
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = t; return M


def rpy(R):
    p = np.arcsin(np.clip(-R[2, 0], -1, 1))
    if abs(np.cos(p)) > 1e-7: r, y = np.arctan2(R[2, 1], R[2, 2]), np.arctan2(R[1, 0], R[0, 0])
    else: r, y = 0.0, np.arctan2(-R[0, 1], R[1, 1])
    return np.degrees([r, p, y])


def rpy2r(v):
    r, p, y = np.radians(v); return rot(EZ, y) @ rot(EY, p) @ rot(EX, r)


def dh(th, d, a, al):
    return H(rot(EZ, th), (0, 0, 0)) @ H(t=(0, 0, d)) @ H(t=(a, 0, 0)) @ H(rot(EX, al))


class Joint:
    """Oś w pozie zerowej, w układzie świata [mm]."""
    def __init__(s, typ, p, u, name, lim, vmax):
        s.typ, s.p, s.u, s.name, s.lim, s.vmax = typ, np.array(p, float), np.array(u, float), name, lim, vmax


def chain_fk(js, F, q):
    """Kinematyka producenta (iloczyn wykładniczy)."""
    M = np.eye(4)
    for j, v in zip(js, q):
        if j.typ == 'R':
            R = rot(j.u, np.radians(v)); M = M @ H(R, j.p - R @ j.p)
        else: M = M @ H(t=j.u * v)
    return M @ F


def to_dh(js, F):
    z = [j.u / np.linalg.norm(j.u) for j in js]
    o = z[0] * ((-js[0].p) @ z[0]) + js[0].p          # rzut początku układu na oś 1
    x = EX - (EX @ z[0]) * z[0]
    if np.linalg.norm(x) < 1e-6: x = EY
    x = x / np.linalg.norm(x)
    base = H(np.stack([x, np.cross(z[0], x), z[0]], 1), o)
    rows, n = [], len(js)
    for i in range(1, n + 1):
        zp = z[i - 1]
        if i == n:                                     # ostatni układ = kołnierz, o ile leży na osi
            o2 = o + zp * ((F[:3, 3] - o) @ zp)
            fz = F[:3, 2]
            if abs(abs(fz @ zp) - 1) < 1e-9: zi, x2 = np.sign(fz @ zp) * zp, F[:3, 0]
            else: zi, x2 = zp, x
        else:
            zi, pi = z[i], js[i].p
            c = np.cross(zp, zi); s = np.linalg.norm(c)
            if s > 1e-7:
                x2 = c / s
                # punkt na osi i+1 najbliższy osi i
                w = pi - o; A = np.array([[1, -zp @ zi], [zp @ zi, -1]]); t = np.linalg.solve(A, [w @ zp, w @ zi])
                o2, foot = pi + zi * t[1], o + zp * t[0]
                g = o2 - foot
                if np.linalg.norm(g) > 1e-6: x2 = x2 * np.sign(x2 @ g)
                elif x2 @ x < -1e-9: x2 = -x2
            else:
                o2 = pi + zi * ((o - pi) @ zi)
                g = o2 - o
                x2 = g / np.linalg.norm(g) if np.linalg.norm(g) > 1e-6 else x
        x2 = x2 - (x2 @ zp) * zp; x2 /= np.linalg.norm(x2)
        th = np.arctan2(np.cross(x, x2) @ zp, x @ x2)
        al = np.arctan2(np.cross(zp, zi) @ x2, zp @ zi)
        rows.append([np.degrees(th), (o2 - o) @ zp, (o2 - o) @ x2, np.degrees(al)])
        o, x = o2, x2
        zlast = zi
    Tn = H(np.stack([x, np.cross(zlast, x), zlast], 1), o)
    return base, rows, np.linalg.inv(Tn) @ F


def dh_fk(base, rows, fl, js, q):
    M = base
    for r, j, v in zip(rows, js, q):
        th, d = (r[0] + v, r[1]) if j.typ == 'R' else (r[0], r[1] + v)
        M = M @ dh(np.radians(th), d, r[2], np.radians(r[3]))
    return M @ fl


def pick_home(js, F, fwd):
    """Poza robocza: przedramię do przodu, kołnierz w dół, z dala od osobliwości nadgarstka."""
    n = len(js); names = [j.name for j in js]
    if any(j.typ == 'P' for j in js):
        k = [j.typ for j in js].index('P')
        q = [0.0] * n; q[k] = round((js[k].lim[0] + js[k].lim[1]) / 2, 1); q[1] = 60.0; q[0] = -30.0
        return q
    best, bq = -1e9, [0.0] * n
    i3, i5 = names.index('J3'), names.index('J5')
    for a in (0, 90, -90):
        for b in (0, 90, -90, 45, -45):
            q = [0.0] * n; q[i3], q[i5] = a, b
            if any(not j.lim[0] <= v <= j.lim[1] for j, v in zip(js, q)): continue
            T = chain_fk(js, F, q)
            u4 = chain_fk(js[:i5], np.eye(4), q)[:3, :3] @ js[i5 - 1].u
            u6 = chain_fk(js, np.eye(4), q)[:3, :3] @ js[-1].u
            s = -T[2, 2] + 1.0 * (T[:3, 3] @ fwd) / 1000 - (3 if np.linalg.norm(np.cross(u4, u6)) < 0.3 else 0) \
                - (3 if T[2, 3] < 0 else 0)
            if s > best + 1e-9: best, bq = s, q
    return bq


def fmt(v): return '%.10g' % (0.0 if abs(v) < 5e-9 else round(v, 9))


def emit(path, meta, js, F, meshes, fwd, src):
    base, rows, fl = to_dh(js, F)
    rng = np.random.default_rng(1); err = 0
    for _ in range(50):
        q = [rng.uniform(*j.lim) for j in js]
        err = max(err, np.abs(chain_fk(js, F, q) - dh_fk(base, rows, fl, js, q)).max())
    if err > 1e-5: raise ValueError(f'DH niezgodne z łańcuchem producenta: {err:g}')
    home = pick_home(js, F, fwd)
    p6 = lambda M: ' '.join(fmt(v) for v in list(M[:3, 3]) + list(rpy(M[:3, :3])))
    L = [f'# {src}', '# Plik utworzony przez tools/import_vendor_models.py']
    L += [f'{k}: {v}' for k, v in meta]
    L += ['convention: standard', 'units: mm deg', '#      typ theta d a alpha qmin qmax vmax nazwa']
    for r, j in zip(rows, js):
        L.append(f'joint: {j.typ} ' + ' '.join(fmt(v) for v in r + list(j.lim) + [j.vmax]) + f' {j.name}')
    L.append('base: ' + p6(base))
    if np.abs(fl - np.eye(4)).max() > 1e-7: L.append('flange: ' + p6(fl))
    L.append('home: ' + ' '.join(fmt(v) for v in home))
    L.append('skeleton: 0')
    for f, fr, M, col, nm in meshes: L.append(f'mesh: "{f}" {fr} zero {p6(M)} 0.001 {col} "{nm}"')
    with open(path, 'w', encoding='utf-8', newline='\n') as fh: fh.write('\n'.join(L) + '\n')
    return err


# ------------------------------------------------------------------ MELFA
def write_stl(path, V):
    n = np.cross(V[:, 1] - V[:, 0], V[:, 2] - V[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-30
    a = np.zeros(len(V), dtype=[('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')])
    a['n'], a['v'] = n, V.reshape(-1, 9)
    with open(path, 'wb') as f: f.write(b'MELFA'.ljust(80, b' ') + struct.pack('<I', len(V)) + a.tobytes())


def melfa_limits(name):
    """RT ToolBox nie podaje zakresów w plikach modeli: poniżej wartości typowe dla serii."""
    if name.startswith('RH'):
        m = re.match(r'RH-(\d+)(FHR|SHR|FH|SH|CH)-?(\d+)(M?)', name)
        size, ser, code = int(m[1]), m[2], m[3]
        stroke = int(code[-2:]) * 10 if len(code) >= 4 else 150
        top = {(3, 'FH'): 150, (6, 'FH'): 333, (6, 'SH'): 297, (3, 'CH'): 180, (6, 'CH'): 200}.get((size, ser), 340)
        if stroke in (120, 170, 270, 300, 380): top = min(top, max(stroke, top - 30))
        return [(-170, 170), (-145, 145), (top - stroke, top), (-360, 360)], [400, 670, 1500, 2000]
    v = [350, 330, 350, 450, 450, 720]
    if re.match(r'RV-(2SQ|2FL|2F)', name): return [(-240, 240), (-120, 120), (0, 160), (-200, 200), (-120, 120), (-360, 360)], v
    if re.match(r'RV-(4F|7FL?($|-))', name): return [(-240, 240), (-120, 120), (0, 161), (-200, 200), (-120, 120), (-360, 360)], v
    if re.match(r'RV-(7FLL|13F|20F)', name): return [(-190, 190), (-90, 150), (-10, 157), (-200, 200), (-120, 120), (-360, 360)], [230, 170, 250, 350, 375, 720]
    if name.startswith('RV-35F'): return [(-180, 180), (-60, 140), (-10, 157), (-200, 200), (-120, 120), (-360, 360)], [170, 150, 170, 250, 250, 350]
    return [(-170, 170), (-92, 135), (-107, 166), (-160, 160), (-120, 120), (-360, 360)], [250, 200, 250, 350, 300, 660]


def import_melfa(src):
    md = os.path.join(src, 'ModelData')
    out = os.path.join(ROOT, 'mitsubishi'); os.makedirs(os.path.join(out, 'stl'), exist_ok=True)
    b = open(os.path.join(md, 'RobotFigureModel.mrsf'), 'rb').read()
    M, o = {}, 12
    while o + 16 <= len(b):
        i, size, col, nv = struct.unpack_from('<4I', b, o)
        V = np.frombuffer(b, '<f4', nv * 3, o + 16).reshape(-1, 3)
        nt = struct.unpack_from('<I', b, o + 16 + nv * 12)[0]
        idx = np.frombuffer(b, '<u4', nt * 3, o + 20 + nv * 12)
        M[i] = (V[idx].reshape(-1, 3, 3), col); o += 8 + size
    b = open(os.path.join(md, 'RobotModelInfoData.rmid'), 'rb').read()
    used, done, skipped = set(), [], []
    ms = list(re.finditer(rb'R[A-Z]-[A-Z0-9\-]{2,}', b))
    for m in ms:
        name = m.group().decode(); rec = b[m.start() + 12:m.start() + 268]
        I = struct.unpack('<%di' % (len(rec) // 4), rec[:len(rec) // 4 * 4]); Fl = struct.unpack('<%df' % len(I), rec[:len(I) * 4])
        n = I[6]
        parts = [(I[7 + 4 * k], np.array(Fl[8 + 4 * k:11 + 4 * k])) for k in range(n + 1)]
        tip = np.array(Fl[7 + 4 * (n + 1):10 + 4 * (n + 1)])
        scara = name.startswith('RH')
        if name.startswith('RP') or (scara and n != 3) or (not scara and n != 6):
            skipped.append((name, f'nietypowa budowa (n={n})')); continue
        if name == 'RV-3SJ': skipped.append((name, 'robot 5-osiowy, w danych figury ma 6 części')); continue
        if 'HR' in name: skipped.append((name, 'SCARA podwieszana – inna struktura')); continue
        P = np.cumsum([p for _, p in parts], axis=0)
        lim, v = melfa_limits(name)
        if scara:
            js = [Joint('R', P[1], EZ, 'J1', lim[0], v[0]), Joint('R', P[2], EZ, 'J2', lim[1], v[1]),
                  Joint('P', P[3], EZ, 'J3', lim[2], v[2]), Joint('R', P[3], EZ, 'J4', lim[3], v[3])]
            F = H(np.diag([1., -1., -1.]), P[3]); frames = [0, 1, 2, 4]
        else:
            js = [Joint('R', P[k], u, f'J{k}', lim[k - 1], v[k - 1]) for k, u in enumerate((EZ, EY, EY, EZ, EY, EZ), 1)]
            F = H(t=P[6] + tip); frames = range(7)
        meshes = []
        for k, (i, _) in enumerate(parts):
            if i not in M: continue
            used.add(i); c = M[i][1]
            meshes.append((f'stl/m{i:03d}.stl', frames[k], H(t=P[k]), '#%02x%02x%02x' % (c & 255, c >> 8 & 255, c >> 16 & 255), f'J{k}' if k else 'Podstawa'))
        grp = 'Mitsubishi MELFA – ' + ('SCARA ' + re.match(r'RH-\d+[A-Z]+?H', name)[0] if scara else '6-osiowe (RV)')
        meta = [('name', name), ('manufacturer', 'Mitsubishi'), ('group', grp), ('order', 41 if scara else 40),
                ('description', 'Geometria i siatki z RT ToolBox2. Zakresy i prędkości osi są typowe dla serii – sprawdź w karcie katalogowej.')]
        emit(os.path.join(out, name + '.robot'), meta, js, F, meshes, EX, 'Dane: RT ToolBox2 (RobotModelInfoData.rmid, RobotFigureModel.mrsf)')
        done.append(name)
    for i in sorted(used): write_stl(os.path.join(out, 'stl', f'm{i:03d}.stl'), M[i][0])
    return done, skipped


# ------------------------------------------------------------------ K-ROSET
def import_kroset(tsv, src):
    import olefile
    from nrbf import parse, deref, Obj
    out = os.path.join(ROOT, 'kawasaki'); os.makedirs(os.path.join(out, 'stl'), exist_ok=True)
    std, mdl = {}, {}
    for l in open(tsv, encoding='utf-8'):
        k, p, _ = l.rstrip('\n').split('\t')
        if '/Robots/Standard/Model/' in p: mdl[p.split('/')[-1].lower()] = k
        elif '/Robots/Standard/' in p: std[p.split('/')[-1]] = k
    done, skipped = [], []

    def params(robot):
        """Ostatni kontroler, w którym są zakresy osi."""
        for f in sorted((f for f in std if f.startswith(robot + '_AS-')), reverse=True):
            try: _, ob = parse(olefile.OleFileIO(os.path.join(src, std[f])).openstream('ControllerData_bin').read())
            except Exception: continue
            r = {}
            for o in ob.values():
                if isinstance(o, Obj):
                    kw = deref(o.f.get('SettingParam+_keyword'), ob)
                    if kw in ('ZULIMIT', 'ZLLIMIT', 'ZJTSPEED'): r.setdefault(kw, deref(o.f.get('_data'), ob))
            if len(r) == 3: return r
        return None

    for f in sorted(x for x in std if x.endswith('.krprj')):
        name = f[:-6]
        try:
            root, ob = parse(olefile.OleFileIO(os.path.join(src, std[f])).openstream('RobotData_bin').read())
            if not root.cls.endswith('.RobotModel'): raise ValueError('zestaw kilku ramion')
            get = lambda o, k: deref(o.f.get(k), ob)
            enum = lambda o, k: get(o, k).f['value__']

            def local(o):
                t = get(o, 'SceneEntity+_localtrans') or get(o, '_localtrans')
                x, y, z, a, b, c = deref(t.f['_value'], ob)
                return H(rot(EZ, np.radians(a)) @ rot(EY, np.radians(b)) @ rot(EZ, np.radians(c)), (x, y, z))

            def kids(o):
                it = get(o, 'Entity+_items')
                return [k for k in (deref(x, ob) for x in deref(it.f['List`1+_items'], ob) or []) if isinstance(k, Obj)] if it else []

            def color(o):
                c = get(o, 'Shape+_color'); v = c.f.get('value', 0) if c else 0
                return '#%06x' % (v & 0xffffff) if v else '#e4e6e8'

            par = params(name)
            if not par: raise ValueError('brak zakresów osi')
            js, meshes, cur, node, F = [], [], local(root), root, None
            copy = []

            def mesh(o, M, fr, nm):
                fn = (get(o, 'Shape+_filename') or '').replace('/', '\\').split('\\')[-1]
                if not fn: return
                if fn.lower() not in mdl: raise ValueError(f'brak siatki {fn}')
                copy.append((mdl[fn.lower()], fn)); meshes.append((f'stl/{fn}', fr, M, color(o), nm))

            while True:
                ch = kids(node)
                for c in ch:
                    if c.cls.endswith(('.Model', '.EnvModel')): mesh(c, cur @ local(c), len(js), 'Podstawa' if not js else f'{js[-1].name} – osłona')
                nxt = [c for c in ch if c.cls.endswith('.ActiveAxis')]
                fl = [c for c in ch if c.cls.endswith('.SceneEntity')]
                if fl and not nxt: F = cur @ local(fl[0]); break
                if len(nxt) != 1: raise ValueError('łańcuch z osiami sprzężonymi (równoległobok / nadgarstek zależny)')
                node = nxt[0]; cur = cur @ local(node)
                k, t, d = get(node, '_axisno'), enum(node, 'AxisModel+_type'), enum(node, 'AxisModel+_direction')
                if not js and k != 1: raise ValueError('oś zewnętrzna przed J1')
                if get(node, '_theta'): raise ValueError('niezerowy kąt początkowy')
                u = cur[:3, :3] @ np.eye(3)[(t - 1) % 3] * d
                js.append(Joint('R' if t <= 3 else 'P', cur[:3, 3], u, f'J{k}',
                                (par['ZLLIMIT'][k - 1], par['ZULIMIT'][k - 1]), par['ZJTSPEED'][k - 1]))
                mesh(node, cur, len(js), f'J{k}')
            if len(js) not in (6, 7): raise ValueError(f'{len(js)} osi')
            z0 = root and local(root)[2, 3]
            note = f' Układ bazowy sterownika leży {z0:g} mm nad podłogą.' if z0 else ''
            fam = {'RS': 'R (małe i średnie)', 'RA': 'R – spawanie', 'BA': 'B – spawanie', 'BX': 'B – zgrzewanie i przenoszenie', 'BT': 'B – zgrzewanie i przenoszenie',
                   'CX': 'B – zgrzewanie i przenoszenie', 'BU': 'B – zgrzewanie i przenoszenie', 'KF': 'K – lakierowanie', 'MC': 'medyczne', 'MS': 'medyczne', 'FS': 'F', 'FA': 'F'}.get(name[:2], 'pozostałe')
            meta = [('name', name), ('manufacturer', 'Kawasaki'), ('group', 'Kawasaki – seria ' + fam if fam not in ('medyczne', 'pozostałe') else 'Kawasaki – ' + fam),
                    ('order', 30), ('description', 'Osie, siatki, zakresy i prędkości z K-ROSET. Przód robota to oś +Y.' + note)]
            emit(os.path.join(out, name + '.robot'), meta, js, F, meshes, EY, f'Dane: K-ROSET 1.8.4 ({f})')
            for k, fn in copy: shutil.copyfile(os.path.join(src, k), os.path.join(out, 'stl', fn))
            done.append(name)
        except (ValueError, KeyError, AttributeError) as e: skipped.append((name, str(e) if isinstance(e, ValueError) else repr(e)))
    return done, skipped


if __name__ == '__main__':
    sys.stdout.reconfigure(encoding='utf-8')
    done, sk = import_melfa(sys.argv[2]) if sys.argv[1] == 'melfa' else import_kroset(sys.argv[2], sys.argv[3])
    print(f'zaimportowano {len(done)}:', ' '.join(done))
    by = collections.defaultdict(list)
    for n, w in sk: by[w].append(n)
    for w, n in by.items(): print(f'pominięto {len(n)} – {w}:', ' '.join(n))
