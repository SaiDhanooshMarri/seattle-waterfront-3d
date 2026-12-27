"""Plans the park along the shore, the planted pier and the observation wheel:   python tools/build_park.py
Beds, bike path, fountain place, playground area and the lawn on the pier come from OpenStreetMap; every object is our own design. Things are pushed aside until no recorded
person, car or older solid is in their way. Writes data/park_v1.json (viewer), data/park_v1.solid.npz (extra solid layer, robot/city.py park=True) and data/park_bikes.json
(cyclists that keep clear of the recorded people and cars). Geometry v1 is only read, never changed.
Concepts used: distance transform for free places, dynamic programming in place, side and time for the cyclists."""
import base64, json, math, os, sys, zlib
import numpy as np
from scipy.ndimage import distance_transform_edt as edt, gaussian_filter1d as smooth
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0] = [os.path.join(ROOT, 'robot'), os.path.join(ROOT, 'tools')]
import geo; from city import City
D = lambda n: os.path.join(ROOT, 'data', n); c = City(); A = c.a; rng = np.random.default_rng(58); LEVELS = ('quiet', 'normal', 'busy'); LB = {k: i for i, k in enumerate(c.labels)}
NOTE = 'Derived from OpenStreetMap, (c) OpenStreetMap contributors, Open Database License 1.0. Objects are our own designs.'
_, F, osm, _, _ = geo.load(D('area.json'))
def shapes(f):
    out = []
    for e in osm:
        t = e.get('tags') or {}
        if e['type'] == 'way' and 'geometry' in e and f(t): out.append(np.c_[F.to([p['lon'] for p in e['geometry']], [p['lat'] for p in e['geometry']])])
    return out
beds = [p[:-1] for p in shapes(lambda t: t.get('natural') == 'scrub' or t.get('landuse') in ('flowerbed', 'shrubs', 'grass')) if -140 < p[:, 0].mean() < -33 and abs(p[:, 1].mean()) < 298 and p[:, 0].max() < -30]
play = [p[:-1] for p in shapes(lambda t: t.get('leisure') == 'playground') if -110 < p[:, 0].mean() < -70 and 200 < p[:, 1].mean() < 270][0]

# ---- recordings: people and cars of all three levels
def street(l):
    d = json.load(open(D(f'street_{l}.json'))); n = d['n']; R = np.cumsum(np.frombuffer(zlib.decompress(base64.b64decode(d['data'])), '<i2').reshape(-1, n), 1, dtype=np.int16).astype(float); k = len(d['cars']); C, Q = R[:k * 4].reshape(k, 4, n), R[k * 4:].reshape(-1, 4, n); on = Q[:, 2] != 32767; run = C[:, 3].astype(int) & 1 > 0
    return dict(dt=d['dt'], n=n, px=np.where(on, Q[:, 0] / 50, np.nan), py=np.where(on, Q[:, 1] / 50, np.nan), cx=np.where(run, C[:, 0] / 50, np.nan), cy=np.where(run, C[:, 1] / 50, np.nan), ch=C[:, 2] / 5000)
rec = {l: street(l) for l in LEVELS}
# ---- free space on a 10 cm grid
X0, Y0, ST = -200., -300., .1; NX, NY = 1750, 6000; gx = X0 + (np.arange(NX) + .5) * ST; gy = Y0 + (np.arange(NY) + .5) * ST; walk = np.zeros((NY, NX), bool); hard = walk.copy()
def mark(M, x, y):
    i, j = np.floor((x - X0) / ST), np.floor((y - Y0) / ST); k = (i >= 0) & (j >= 0) & (i < NX) & (j < NY); M[j[k].astype(int), i[k].astype(int)] = True
for r in rec.values():
    for u in np.linspace(0, 1, 5)[:-1]:
        dx, dy = np.diff(r['px']), np.diff(r['py']); ok = np.hypot(dx, dy) < 2; mark(walk, (r['px'][:, :-1] + u * dx)[ok], (r['py'][:, :-1] + u * dy)[ok])
        for a in (-2.2, -1.1, 0, 1.1, 2.2):
            for b in (-.9, 0, .9): v = ~np.isnan(r['cx']); mark(walk, (r['cx'] + a * np.cos(r['ch']) - b * np.sin(r['ch']))[v], (r['cy'] + a * np.sin(r['ch']) + b * np.cos(r['ch']))[v])
for o in json.load(open(D('demo_paths.json')))['objects']: P = np.array(o['pos']); low = P[:, 2] - c.surface(P[:, 0], P[:, 1]) < 12; mark(walk, P[low, 0], P[low, 1])
SOFT = {'kerb', 'wire', 'tree_crown', 'awning', 'far_building', 'boat', 'pile'}; qz = lambda q: math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
def fill(M, x, y, r, hx, hy, round_=False):
    R = math.hypot(hx, hy) + .1; i0, i1 = np.searchsorted(gx, [x - R, x + R]); j0, j1 = np.searchsorted(gy, [y - R, y + R]); u, v = np.meshgrid(gx[i0:i1] - x, gy[j0:j1] - y); a, b = u * math.cos(r) + v * math.sin(r), v * math.cos(r) - u * math.sin(r); m = np.hypot(a, b) <= hx if round_ else (np.abs(a) <= hx) & (np.abs(b) <= hy)
    if M is None: return (slice(j0, j1), slice(i0, i1)), m
    M[j0:j1, i0:i1] |= m
for t, k, p, q, s in zip(A['prim_type'], A['prim_kind'], A['prim_pos'], A['prim_quat'], A['prim_size']):
    if c.kinds[k] in SOFT or not (X0 < p[0] < X0 + NX * ST): continue
    if t == 0: fill(hard, *p[:2], qz(q), max(s[0], .05), max(s[1], .05))
    elif t == 1 or t == 2: fill(hard, *p[:2], 0, max(s[0], .05), 0, True) if abs(q[0]) > .99 else fill(hard, *p[:2], qz(q), s[1], .1)
GX, GY = np.meshgrid(gx, gy); lab = c.label(GX.ravel(), GY.ravel()).reshape(GX.shape); hard |= lab == LB['building']; dWalk = edt(~walk) * ST; own = np.zeros_like(hard); dHard = edt(~hard) * ST; del GX, GY
near = lambda M, x, y: float(M[int((y - Y0) / ST), int((x - X0) / ST)])

# ---- solid layer and list of things
KIND = []; solid = dict(type=[], kind=[], pos=[], quat=[], size=[], obj=[]); things = []; missed = []
def prim(kind, typ, pos, size, quat=(1, 0, 0, 0)):
    if kind not in KIND: KIND.append(kind)
    for k, v in zip(('type', 'kind', 'pos', 'quat', 'size', 'obj'), (typ, KIND.index(kind), pos, quat, size, len(things) - 1)): solid[k].append(v)
def yawq(r): return (math.cos(r / 2), 0, 0, math.sin(r / 2))
def between(kind, a, b, r):                                # capsule from a to b
    a, b = np.array(a, float), np.array(b, float); d = b - a; L = np.linalg.norm(d); d /= L; w = 1 + d[2]; q = np.array([w, -d[1], d[0], 0]) if w > 1e-6 else np.array([0, 1, 0, 0]); prim(kind, 2, (a + b) / 2, (r, L / 2, 0), q / np.linalg.norm(q))
def put(t, x, y, r, foot, labels=('sidewalk', 'deck'), clear=.45, gap=.35, search=4., **k):
    """nearest free place to (x, y): foot = list of (dx, dy, half length, half width) or (dx, dy, radius)"""
    L = [LB[l] for l in labels]; best = None; ns = int(search / .25)
    for dx, dy in sorted(((i * .25, j * .25) for i in range(-ns, ns + 1) for j in range(-ns, ns + 1)), key=lambda p: math.hypot(*p)):
        if math.hypot(dx, dy) > search: break
        fine = True; cells = []
        for f in foot:
            u, v = x + dx + f[0] * math.cos(r) - f[1] * math.sin(r), y + dy + f[0] * math.sin(r) + f[1] * math.cos(r); q, m = fill(None, u, v, r, f[2], f[3] if len(f) > 3 else 0, len(f) == 3)
            if not (np.isin(lab[q][m], L).all() and (dWalk[q][m] > clear).all() and (dHard[q][m] > gap).all() and not own[q][m].any()): fine = False; break
            cells.append((u, v, f))
        if fine: best = (x + dx, y + dy); break
    if not best: missed.append(f'{t} {x:.0f} {y:.0f}'); return None
    for u, v, f in cells: fill(own, u, v, r, f[2] + gap, (f[3] + gap) if len(f) > 3 else 0, len(f) == 3)
    things.append(dict(t=t, x=round(best[0], 2), y=round(best[1], 2), r=round(r, 3), **k)); return best
def loc(p, r, dx, dy): return p[0] + dx * math.cos(r) - dy * math.sin(r), p[1] + dx * math.sin(r) + dy * math.cos(r)
Z = lambda x, y: float(c.surface(x, y))
def tree(x, y, sp, h, r2, z=None):
    b = {'conifer': 1.0, 'maple': 1.9}.get(sp, 2.4) * (1 if h > 6 else .85); tr = round(.06 + .0092 * h, 3); things.append(dict(t='tree', x=round(x, 2), y=round(y, 2), r=0, z=None if z is None else round(z, 3), sp=sp, h=round(h, 2), r2=round(r2, 2), b=round(b, 2), tr=tr)); z = Z(x, y) if z is None else z; hh = b + .45 * (h - b)
    prim('tree_trunk', 1, (x, y, z + hh / 2 - .1), (tr, hh / 2 + .1, 0)); prim('tree_crown', 3, (x, y, z + (b + h) / 2), (r2, r2, (h - b) / 2))

# wheel at the seaward end of the long pier: disc along the end of the pier, seen from the bay and from the promenade
W = dict(R=22.3, hub=24.9, n=26, yaw=math.radians(43), legs=[[4.3, 7.6], [4.3, -7.6], [-4.3, 7.6], [-4.3, -7.6]], axle=2.3); w = put('wheel', -172., 195.8, W['yaw'], [(0, 0, 6.8, 2.4)] + [(a[1], a[0], .75) for a in W['legs']], labels=('deck',), clear=.4, gap=.25, search=7, R=W['R'], hub=W['hub'], n=W['n'], legs=W['legs'], axle=W['axle'])
if w:
    z, r = Z(*w), W['yaw']; prim('wheel_base', 0, (*w, z + .6), (6.8, 2.4, .65), yawq(r)); hub = z + W['hub']
    for a, b in W['legs']: between('wheel_leg', (*loc(w, r, b, a), z), (*loc(w, r, 0, math.copysign(W['axle'], a)), hub), .42)
    between('wheel_hub', (*loc(w, r, 0, -2.9), hub), (*loc(w, r, 0, 2.9), hub), .8); q = np.array([math.cos(r / 2), 0, 0, math.sin(r / 2)]); s = math.sqrt(.5); prim('wheel_disc', 1, (*w, hub), (W['R'] + 1.6, 1.4, 0), (q[0] * s, q[0] * s, q[3] * s, q[3] * s))
    put('booth', -179, 203.5, 0, [(0, 0, 1.3, 1.1)], labels=('deck',), clear=.4, gap=.3, search=8)
# the planted pier with fountain and playground
f = put('fountain', -74.5, 162.5, 0, [(0, 0, 3.4)], clear=.55, search=6, R=3.4)
play_c = play.mean(0); e = play[1] - play[0]; pa = math.atan2(e[1], e[0]); inplay = lambda x, y: bool(geo.inside(play, np.array([x]), np.array([y]))[0])
for t, x, y, r, foot in [('tower', -85.6, 230.6, 1.15, [(0, 0, 1.5, 1.5), (3.3, 0, 2.0, .6)]), ('net', -86.6, 253.6, 0, [(0, 0, 2.9)]), ('swing', -91.6, 247.4, 1.02, [(0, 0, 2.4, 1.7)]), ('hill', -95.8, 240.6, 0, [(0, 0, 1.9)]), ('hill', -96.8, 236.8, 0, [(0, 0, 1.3)]), ('springer', -83.2, 239.0, .6, [(0, 0, .7, .5)]), ('springer', -81.9, 236.6, 2.2, [(0, 0, .7, .5)]), ('posts', -86.5, 238.5, .9, [(0, 0, 1.9, .5)]), ('posts', -88.5, 249.5, 2.2, [(0, 0, 1.9, .5)])]:
    put(t, x, y, r, foot, labels=('deck',), clear=.5, search=5, **({'R': foot[0][2]} if t == 'hill' else {}))
for x, y, L, B, r in [(-84.5, 171.5, 7, 2.4, 2.58), (-86, 196.0, 8, 2.6, 2.58), (-93, 196.5, 7, 2.6, 2.58), (-73.5, 188, 7, 2.6, 0), (-71.6, 196, 6, 2.2, 1.57), (-71.4, 180, 6, 2.2, 1.57), (-90, 224.0, 6.5, 2.0, 2.58), (-86.5, 183.5, 6, 2.2, 1.02), (-82.5, 163, 6, 2.4, 1.2), (-77, 153.5, 6, 2.2, 2.58), (-71.8, 228, 7, 2.6, 1.57), (-71.4, 246, 6, 2.4, 1.57), (-71.4, 262, 8, 2.6, 1.57)]:
    put('island', x, y, r, [(0, 0, L / 2, B / 2)], clear=.6, gap=.6, search=5, L=L, B=B)
for x, y, r in [(-121.5, 203.5, 2.58 + 1.57 + 1.57), (-112, 203.0, 2.58), (-108.5, 225.5, 1.02), (-102, 236, 1.02), (-78.5, 219.5, 2.58), (-93, 229.5, 2.58), (-80.5, 157.5, 2.58), (-70.2, 172.5, 1.57), (-104, 173.5, 2.58), (-91.5, 252.5, 1.02)]: put('longbench', x, y, r, [(0, 0, 2.3, .3)], clear=.5, search=5)
for x, y in [(-79, 168.5), (-70, 208.5), (-104.5, 203), (-94, 222.5)]: put('bin', x, y, 0, [(0, 0, .33)], search=4)
for x, y in [(-129, 188), (-124, 197.5), (-115, 211.0), (-108, 222.5), (-101.5, 233.5), (-94.5, 245), (-88, 256), (-90, 178), (-79.5, 189.5), (-80, 206), (-95, 214), (-72, 214)]: put('raillamp', x, y, math.pi, [(0, 0, .14)], clear=.5, gap=.8, search=4)
for x, y in [(-76, 174), (-73.8, 176.5), (-78.2, 177), (-76, 179.5), (-79.8, 173.5)]: put('bistro', x, y, float(rng.uniform(0, 2)), [(0, 0, .95)], clear=.45, search=3)
# promenade
for x, y in [(-60.6, 146), (-60.4, -122)]:
    k = put('kiosk', x, y, math.pi, [(0, 0, 1.35, 1.9)], clear=.7, gap=.8, search=9)
    if k:
        for dy in (-4.2, 4.2, -6.6, 6.6): put('bistro', k[0], k[1] + dy, 0, [(0, 0, .95)], clear=.45, search=3)
edge = lambda y: min([p[:, 0].min() for p in beds if p[:, 1].min() < y < p[:, 1].max()] or [-56.])
for y in np.arange(-262, 292, 15.): put('longbench', max(edge(y), -57) - 1.1, y, math.pi / 2, [(0, 0, 2.3, .3)], clear=.45, search=3.5)
for y in np.arange(-256, 292, 27.): put('raillamp', max(edge(y), -57) - .5, y, math.pi, [(0, 0, .14)], clear=.45, gap=.8, search=3.5)
for y in np.arange(-240, 292, 48.): put('bin', max(edge(y), -57) - .8, y, math.pi, [(0, 0, .33)], search=4)
for y in (-196, -100, -12, 50, 77, 132, 212): put('bikerack', -50, y, 0, [(0, 0, .75, 1.0)], clear=.5, gap=.4, search=7, n=int(rng.integers(1, 4)))

for i, t in enumerate(things):                             # solids of the things above
    k = t['t']; x, y, r = t['x'], t['y'], t['r']; z = Z(x, y); q = yawq(r); solid_n = len(solid['type']); at = lambda dx, dy, h: (*loc((x, y), r, dx, dy), z + h); box = lambda kind, dx, dy, z0, z1, a, b: prim(kind, 0, at(dx, dy, (z0 + z1) / 2), (a, b, (z1 - z0) / 2), q); cyl = lambda kind, dx, dy, z0, z1, R: prim(kind, 1, at(dx, dy, (z0 + z1) / 2), (R, (z1 - z0) / 2, 0))
    if k == 'longbench': box('bench', 0, 0, -.05, .46, 2.25, .26)
    elif k == 'bin': cyl('bin', 0, 0, -.05, .99, .31)
    elif k == 'raillamp': cyl('raillamp', 0, 0, -.05, 3.66, .14)
    elif k == 'bikerack': box('bikerack', 0, 0, -.05, 1.05, .7, .95)
    elif k == 'bistro': cyl('cafe', 0, 0, -.05, .76, .36); [cyl('cafe', .72 * math.cos(a), .72 * math.sin(a), -.05, .48, .19) for a in (.4, 2.5, 4.6)]
    elif k == 'kiosk': box('kiosk', 0, 0, -.05, 2.72, 1.25, 1.8); box('kiosk', .25, 0, 2.72, 2.95, 1.85, 2.2)
    elif k == 'booth': box('kiosk', 0, 0, -.05, 2.6, 1.2, 1.0)
    elif k == 'island': box('planter', 0, 0, -.05, .52, t['L'] / 2, t['B'] / 2)
    elif k == 'fountain': cyl('fountain', 0, 0, -.05, .50, t['R']); cyl('fountain', 0, 0, .5, 1.5, .95)
    elif k == 'tower': box('play', 0, 0, -.05, 3.6, 1.15, 1.15); a = math.atan2(1.45, 3.4); prim('play', 0, at(2.9, 0, .95), (1.95, .33, .16), tuple(np.array([q[0] * math.cos(a / 2), -q[3] * math.sin(a / 2), q[0] * math.sin(a / 2), q[3] * math.cos(a / 2)])))
    elif k == 'net': [cyl('play', 0, 0, z0, z0 + 1.25, R) for z0, R in ((-.05, 2.7), (1.2, 2.05), (2.45, 1.4), (3.7, .75))]
    elif k == 'swing': [box('play', s * 2.2, 0, -.05, 2.5, .12, 1.3) for s in (-1, 1)]; box('play', 0, 0, 2.38, 2.55, 2.3, .08); [box('play', s * .75, 0, .4, .5, .25, .12) for s in (-1, 1)]
    elif k == 'hill': prim('play', 3, at(0, 0, 0), (t['R'], t['R'], t['R'] * .42))
    elif k == 'springer': box('play', 0, 0, -.05, .85, .5, .16)
    elif k == 'posts': [cyl('play', d, .22 * (-1) ** j, -.05, .25 + .12 * (j % 3), .16) for j, d in enumerate((-1.5, -.9, -.3, .3, .9, 1.5))]
    for j in range(solid_n, len(solid['type'])): solid['obj'][j] = i
isl = [t for t in things if t['t'] == 'island']
# trees: natural groups in the beds, never in the way of anyone, none under or in another one
T = [np.array(p[:2]) for p, k in zip(A['prim_pos'], A['prim_kind']) if c.kinds[k] == 'tree_trunk']; lamp = np.array([p[:2] for p, k in zip(A['prim_pos'], A['prim_kind']) if c.kinds[k] in ('lamp', 'signal')]); n0 = len(T); tries = 0; lawn = min(beds, key=lambda p: p[:, 0].mean()); area = np.array([abs(geo.area(p)) for p in beds]); TARGET = 20; made = 0
while made < TARGET and tries < 60000:
    tries += 1; b = beds[rng.choice(len(beds), p=area / area.sum())]; p = rng.uniform(b.min(0), b.max(0))
    if abs(p[1]) > 292 or not geo.inside(b, p[:1], p[1:])[0] or lab[int((p[1] - Y0) / ST), int((p[0] - X0) / ST)] != LB['planting'] or near(dWalk, *p) < .7 or near(dHard, *p) < 1.: continue
    o = p + np.array([[.8, 0], [-.8, 0], [0, .8], [0, -.8]])
    if not geo.inside(b, o[:, 0], o[:, 1]).all() or np.hypot(*(lamp - p).T).min() < 2.6: continue
    d = min(np.hypot(*(q - p)) for q in T); sp = str(rng.choice(['conifer', 'maple', 'plane', 'linden'], p=[.10, .42, .24, .24])); h = {'conifer': rng.uniform(5, 10), 'maple': rng.uniform(4.2, 6.6), 'plane': rng.uniform(6.5, 9), 'linden': rng.uniform(5.5, 8.5)}[sp]; r2 = h * {'conifer': .20, 'maple': .40, 'plane': .33, 'linden': .29}[sp]
    if d < rng.choice([3.6, 5.5, 8.5]) + r2 * .5: continue
    T.append(p); tree(*p, sp, h, r2); made += 1
for i, t in enumerate(isl):
    if i % 3 != 1: h = rng.uniform(4.2, 5.4); tree(*loc((t['x'], t['y']), t['r'], t['L'] * .22, 0), 'maple', h, h * .36, Z(t['x'], t['y']) + .42)

# ---- cyclists on the mapped two-way path
W_ = [p for p in shapes(lambda t: t.get('highway') == 'cycleway' and bool(t.get('name')) or t.get('highway') == 'cycleway' and t.get('oneway') == 'no') if p[:, 0].max() < -36 and p[:, 1].max() > -300 and p[:, 1].min() < 300]
P = np.concatenate([p if p[0, 1] < p[-1, 1] else p[::-1] for p in sorted(W_, key=lambda p: p[:, 1].mean())]); P = P[np.argsort(P[:, 1], kind='stable')]; P = P[np.r_[True, np.diff(P[:, 1]) > .3]]; yy = np.arange(-299, 299.01, .5); xx = smooth(np.interp(yy, P[:, 1], P[:, 0]), 3); s = np.r_[0, np.cumsum(np.hypot(np.diff(xx), np.diff(yy)))]; ss = np.arange(0, s[-1], 1.); path = np.c_[np.interp(ss, s, xx), np.interp(ss, s, yy)]
ok = np.isin(c.label(path[:, 0], path[:, 1]), [LB[k] for k in ('sidewalk', 'planting', 'crossing', 'ramp', 'deck')]); print('path', round(s[-1]), 'm; on park ground', round(float(ok.mean()), 3), 'labels off it', set(np.array(c.labels)[c.label(path[~ok, 0], path[~ok, 1])]))
CS = .2; sf = np.arange(0, s[-1], CS); cx, cy = np.interp(sf, s, xx), np.interp(sf, s, yy); tx, ty = np.gradient(cx), np.gradient(cy); l = np.hypot(tx, ty); tx /= l; ty /= l; OFF = np.array([-1.15, -.75, -.35, .0, .35, .75, 1.15]); NS = len(sf); stat = np.array([[near(dHard, cx[i] + ty[i] * o, cy[i] - tx[i] * o) < .85 + .25 * (cy[i] < -272) or own[int((cy[i] - tx[i] * o - Y0) / ST), int((cx[i] + ty[i] * o - X0) / ST)] for i in range(NS)] for o in OFF])
from scipy.spatial import cKDTree
KT = cKDTree(np.c_[cx, cy]); wide = 1.2; bikes = {}
def blocked(r, extra):
    """[time, side, place] occupied by people, cars or earlier cyclists"""
    n = r['n']; B = np.repeat(stat[None], n, 0); pts = [np.c_[np.tile(np.arange(n), len(r['px'])), r['px'].ravel(), r['py'].ravel(), np.zeros(r['px'].size)]]
    for a in np.arange(-2.5, 2.6, .8):
        for b in (-1, 0, 1): pts.append(np.c_[np.tile(np.arange(n), len(r['cx'])), (r['cx'] + a * np.cos(r['ch']) - b * np.sin(r['ch'])).ravel(), (r['cy'] + a * np.sin(r['ch']) + b * np.cos(r['ch'])).ravel(), np.zeros(r['cx'].size)])
    pts += [np.c_[np.arange(n), e, np.ones(n)] for e in extra]; q = np.concatenate(pts); q = q[~np.isnan(q[:, 1])]; d, i = KT.query(q[:, 1:3], distance_upper_bound=3.5); m = np.isfinite(d); q, i = q[m], i[m]; side = (q[:, 1] - cx[i]) * ty[i] - (q[:, 2] - cy[i]) * tx[i]
    for (t, _, _, e), i, v in zip(q, i, side): B[int(t), np.abs(OFF - v) < wide, max(0, i - int((1.7 + .9 * e) / CS)):i + int((1.7 + .9 * e) / CS) + 1] = True
    return B
def ride(B, t0, north):
    """cheapest way through place, side and speed; speed changes by at most one step (1 m/s) in 0.4 s"""
    n = len(B); B = B if north else B[:, :, ::-1]; V = 6; INF = 1e9; want = np.abs(OFF - (.75 if north else -.75)) * .5; cost = np.full((V, len(OFF), NS), INF); cost[4, 5 if north else 1, 0] = 0; back = []; H = 2
    for t in range(t0 + H, n, H):
        new = np.full_like(cost, INF); src = np.zeros(cost.shape, np.int8)
        for v in range(V):
            k = v * H; pre = np.full((len(OFF), NS), INF); who = np.zeros((len(OFF), NS), np.int8)
            for dv in (0, -1, 1):
                if not 0 <= v + dv < V: continue
                for do in (0, -1, 1):
                    if do and v < 2: continue
                    g = np.full((len(OFF), NS), INF); a, b = max(0, do), min(len(OFF), len(OFF) + do); g[a - do:b - do] = cost[v + dv, a:b] + abs(dv) * .15 + abs(do) * .35; m = g < pre; pre[m] = g[m]; who[m] = (dv + 1) * 3 + do + 1
            mv = np.full_like(pre, INF); mv[:, k:] = pre[:, :NS - k] if k else pre; sw = np.zeros_like(who); sw[:, k:] = who[:, :NS - k] if k else who; mv += (4 - v) ** 2 * .12 + want[:, None]; mv[B[t] | B[t - 1]] = INF; new[v] = mv; src[v] = sw
        cost = new; back.append(src); done = cost[:, :, -6:]
        if done.min() < INF / 2:
            v, o, i = np.unravel_index(done.argmin(), done.shape); i += NS - 6; way = [(o, i)]
            for S in back[::-1]: w = S[v, o, i]; i -= v * H; v, o = v + w // 3 - 1, o + w % 3 - 1; way.append((o, i))
            o, i = np.array(way[::-1]).T; tt = np.arange(len(o)) * H; te = np.arange(tt[-1] + 1); f = smooth(np.interp(te, tt, i.astype(float)), 3, mode='nearest'); o = smooth(np.interp(te, tt, OFF[o]), 4, mode='nearest'); f = f if north else NS - 1 - f; g = lambda a: np.interp(f, np.arange(NS), a); out = np.full((n, 2), np.nan); out[t0:t0 + len(f)] = np.c_[g(cx) + g(ty) * o, g(cy) - g(tx) * o]; return out
    return None
for l in LEVELS:
    r = rec[l]; got = []
    for t0, north in ((0, True), (90, False), (330, True), (420, False), (600, False), (640, True)):
        w = ride(blocked(r, got), t0, north)
        if w is not None: got.append(w)
    q = []
    for w in got: m = np.flatnonzero(~np.isnan(w[:, 0])); m = np.r_[m[::2], m[-1:]] if len(m) % 2 == 0 else m[::2]; q.append(dict(t0=round(float(m[0]) * r['dt'], 2), dt=r['dt'] * 2, xy=np.round(w[m] * 100).astype(int).ravel().tolist()))
    bikes[l] = dict(length=round(r['n'] * r['dt'], 2), riders=q); print(l, len(got), 'cyclists, travel times', [round((~np.isnan(w[:, 0])).sum() * r['dt']) for w in got])
json.dump(dict(about=NOTE + ' Cyclists on the mapped bike path, planned around the recorded people and cars. xy in cm.', **bikes), open(D('park_bikes.json'), 'w'), separators=(',', ':'))
json.dump(dict(about=NOTE, beds=[np.round(p, 2).tolist() for p in beds], play=np.round(play, 2).tolist(), path=np.round(path[path[:, 1] > -272], 2).tolist(), width=3.4, things=things), open(D('park_v1.json'), 'w'), separators=(',', ':'))
S = solid; np.savez_compressed(D('park_v1.solid.npz'), meta=np.array(json.dumps(dict(name='park_v1', on_top_of='seattle_v1', about=NOTE, kinds=KIND))), prim_type=np.array(S['type'], np.int8), prim_kind=np.array(S['kind'], np.int16), prim_obj=np.array(S['obj'], np.int32), prim_pos=np.array(S['pos'], np.float32), prim_quat=np.array(S['quat'], np.float32), prim_size=np.array(S['size'], np.float32))
n = {}; [n.__setitem__(t['t'], n.get(t['t'], 0) + 1) for t in things]; print(n, 'solids', len(S['type']), 'beds', len(beds), round(area.sum()), 'm2'); print('no place for:', missed); print('wheel', [t for t in things if t['t'] == 'wheel'])
