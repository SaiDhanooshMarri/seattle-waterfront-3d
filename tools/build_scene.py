"""Turn the cached raw data of one area into one scene file, in metres, in the local frame of geo.py.
Usage: python tools/build_scene.py [data/area.json]        ->  data/<name>.scene.json   (format: see SCENE_FORMAT.md)
Concepts used: signed distance fields, morphological opening for round street corners, horizon-angle sky visibility."""
import base64, re, sys, zlib
import numpy as np
from scipy import ndimage as ND
from geo import *
from lidar import Lidar

AREA = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, 'data', 'area.json')
A, F, OSM, NEAR, CTX = load(AREA); LID = Lidar(F)
HX, HY = A['half']; HALF = np.array([HX, HY], float); RES = .25; WATER = A.get('water', 1.3); rng = np.random.default_rng(A.get('seed', 7))
STREET = {'primary', 'secondary', 'tertiary', 'residential', 'unclassified', 'living_street', 'trunk'}
OFF = np.array(A.get('offset', [0, 0]), float); TILE = 'offset' in A       # tiles of the larger area: same rules as the first square, own local frame
r2 = lambda v: np.round(np.asarray(v, float), 2).tolist()
G = lambda e: np.array(F.to([p['lon'] for p in e['geometry']], [p['lat'] for p in e['geometry']])).T
tags = lambda e: e.get('tags', {})
ways = [(tags(e), G(e)) for e in OSM if e['type'] == 'way' and 'geometry' in e]
nodes = [(tags(e), np.array(F.to(e['lon'], e['lat']))) for e in OSM if e['type'] == 'node' and tags(e)]
for e in OSM:                                            # outer rings of area relations count as ways
    if e['type'] == 'relation':
        ways += [(tags(e), G(m)) for m in e['members'] if m.get('role') == 'outer' and len(m.get('geometry', [])) > 3 and m['geometry'][0] == m['geometry'][-1]]

# ---------------------------------------------------------------- raster helper: a window with its own resolution
class Grid:
    def __init__(s, x0, y0, x1, y1, r):
        s.x0, s.y0, s.r = x0, y0, r; s.w = int(round((x1 - x0) / r)); s.h = int(round((y1 - y0) / r))
        s.X, s.Y = np.meshgrid(x0 + (np.arange(s.w) + .5) * r, y0 + (np.arange(s.h) + .5) * r)
    def new(s, v): return np.full((s.h, s.w), v, np.float32)
    def win(s, lo, hi, pad=0):
        c = lambda v, n: int(min(max(v, 0), n)); return slice(c((lo[1] - pad - s.y0) / s.r, s.h), c((hi[1] + pad - s.y0) / s.r + 1, s.h)), slice(c((lo[0] - pad - s.x0) / s.r, s.w), c((hi[0] + pad - s.x0) / s.r + 1, s.w))
    def fill(s, m, p):
        w = s.win(p.min(0), p.max(0)); 
        if m[w].size: m[w] |= inside(p, s.X[w], s.Y[w])
    def line(s, d, p, hw, pad=9):                         # d = min(d, distance to the line - half width)
        for a, b in zip(p[:-1], p[1:]):
            w = s.win(np.minimum(a, b), np.maximum(a, b), hw + pad)
            if not d[w].size: continue
            X, Y = s.X[w] - a[0], s.Y[w] - a[1]; u = b - a; t = np.clip((X * u[0] + Y * u[1]) / max(1e-9, u @ u), 0, 1); d[w] = np.minimum(d[w], np.hypot(X - t * u[0], Y - t * u[1]) - hw)
    def at(s, m, x, y, order=1):
        if np.ndim(x) == 0:
            u = min(max((x - s.x0) / s.r - .5, 0), m.shape[1] - 1.001); v = min(max((y - s.y0) / s.r - .5, 0), m.shape[0] - 1.001); i, j = int(u), int(v); p, q = u - i, v - j; return float((m[j, i] * (1 - p) + m[j, i + 1] * p) * (1 - q) + (m[j + 1, i] * (1 - p) + m[j + 1, i + 1] * p) * q)
        return ND.map_coordinates(m, [(np.asarray(y, float) - s.y0) / s.r - .5, (np.asarray(x, float) - s.x0) / s.r - .5], order=order, mode='nearest')
def sdf(m, r): return (ND.distance_transform_edt(m) - ND.distance_transform_edt(~m)) * r

def rounded(road, r, rad):
    """road: distance (negative on the road). Rounds the outer corners of the blocks and keeps small islands."""
    def opened(q):
        core = road > q; return (q - ND.distance_transform_edt(~core) * r) if core.any() else np.full(road.shape, -9., np.float32)
    big = opened(rad); lab, n = ND.label(road > .1); has = np.zeros(n + 1, bool); has[np.unique(lab[road > rad])] = True; has[0] = False; small = opened(.6); small[has[lab]] = -9
    return ND.gaussian_filter(np.maximum(big, small), .35 / r)

# ---------------------------------------------------------------- streets
crossings = [g for t, g in ways if t.get('footway') == 'crossing' and t.get('highway') == 'footway']
def seg_dist(p, g):
    a, b = g[:-1], g[1:]; u = b - a; t = np.clip(((p - a) * u).sum(1) / np.maximum(1e-9, (u * u).sum(1)), 0, 1); q = a + u * t[:, None]; d = np.hypot(*(p - q).T); k = int(d.argmin()); return d[k], k, q[k]
raw = [(t, g) for t, g in ways if t.get('highway') in STREET and t.get('tunnel') in (None, 'no') and (int(float(t.get('layer', 0))) <= 0 or TILE and t.get('bridge') == 'yes') and t.get('area') != 'yes']
raw = [v for v in raw if v[1].mean(0)[0] > A.get('seawall_x', -1e9)]     # vehicle lanes on the piers are car parks here
raw.sort(key=lambda v: (TILE and v[0].get('bridge') == 'yes', TILE and v[1].mean(0)[0] + OFF[0] < -67, abs(v[1].mean(0) + OFF).max()))
raw_alley = [(t, g) for t, g in ways if t.get('highway') == 'service' and t.get('service') == 'alley' and 'tunnel' not in t and 'layer' not in t]
measured = {}
for c in crossings:                                       # a mapped crossing runs from kerb to kerb: its length is the width of the street
    L = np.hypot(*np.diff(c, axis=0).T).sum(); m = c.mean(0); u = (c[-1] - c[0]) / max(1e-6, np.hypot(*(c[-1] - c[0])))
    if L < 5 or abs(m + OFF).max() > 900: continue
    best = min(((*seg_dist(m, g), t, g) for t, g in raw), key=lambda v: v[0]); d, k, _, t, g = best; v = g[k + 1] - g[k]; v = v / max(1e-6, np.hypot(*v))
    if d < 5 and abs(u @ v) < .35: measured.setdefault(t.get('name'), []).append(L)
names = {}; streets = []
invent = ['Harbour Row', 'Mill Street', 'Cedar Avenue', 'Ferry Street', 'Tide Street', 'Beacon Avenue', 'Quarry Street', 'Orchard Street', 'Signal Avenue', 'Granite Street', 'Linden Street', 'Anchor Street', 'Summit Avenue', 'Union Row', 'Copper Street']
def dual(t, g):                                           # another carriageway of the same street beside this one
    m = g[len(g) // 2 - 1:len(g) // 2 + 1].mean(0); return t.get('oneway') == 'yes' and any(t2.get('name') == t.get('name') and g2 is not g and t2.get('oneway') == 'yes' and 4 < seg_dist(m, g2)[0] < 16 for t2, g2 in raw)
for t, g in raw + raw_alley:
    if abs(g).max(0).min() > 1500: continue
    al = t['highway'] == 'service'; lanes = 1 if al else int(float(t.get('lanes', 2))); one = t.get('oneway') in ('yes', '-1'); g = g[::-1] if t.get('oneway') == '-1' else g; key = t.get('name'); du = not al and dual(t, g)
    w = 5. if al else lanes * 3.25 + .9 if du else float(np.clip(np.median(measured[key]), 6, 20)) if key in measured else lanes * 3.2 + 2.5
    if key not in names: names[key] = invent[len(names)] if len(names) < len(invent) else 'Street %d' % len(names)
    streets.append(dict(name=names[key], kind='alley' if al else 'street', width=round(w, 2), lanes=lanes, oneway=one, dual=du, pts=g))
print('streets', len(streets), 'widths from crossings', {names[k]: (round(float(np.median(v)), 1), len(v)) for k, v in measured.items() if k in names})

# ---------------------------------------------------------------- shoreline: land lies on the right-hand... of the mapped coastline (water on the right of the way by the mapping rules)
def coast_polygon():
    seg = [g for t, g in ways if t.get('natural') == 'coastline']; chains = []
    while seg:
        c = seg.pop(); go = True
        while go:
            go = False
            for i, s in enumerate(seg):
                if np.hypot(*(s[0] - c[-1])) < .5: c = np.vstack([c, s[1:]]); seg.pop(i); go = True; break
                if np.hypot(*(s[-1] - c[0])) < .5: c = np.vstack([s[:-1], c]); seg.pop(i); go = True; break
        chains.append(c)
    c = max(chains, key=len); s = 1 if c[0][1] > c[-1][1] else -1            # close it far inland (+x)
    return np.vstack([c, [[4000, c[-1][1] - 500 * s], [4000, c[0][1] + 500 * s]]]), chains
COAST, chains = coast_polygon(); print('coast points', len(COAST), 'chains', [len(c) for c in chains])
piers = [g for t, g in ways if t.get('man_made') == 'pier' and np.allclose(g[0], g[-1]) and t.get('floating') != 'yes' and t.get('mooring') != 'ferry']
floats = [g for t, g in ways if t.get('man_made') == 'pier' and np.allclose(g[0], g[-1]) and (t.get('floating') == 'yes' or t.get('mooring') == 'ferry')]

# ---------------------------------------------------------------- buildings: mapped outline + roof heights measured by the USGS lidar survey, else map tags, else an estimate
def simplify(p, e=.35):
    p = np.asarray(p); p = p[:-1] if np.allclose(p[0], p[-1]) else p
    def dp(a):
        if len(a) < 3: return a
        u = a[-1] - a[0]; L = np.hypot(*u); d = np.abs(u[0] * (a[:, 1] - a[0, 1]) - u[1] * (a[:, 0] - a[0, 0])) / L if L > 1e-6 else np.hypot(*(a - a[0]).T); k = int(d.argmax())
        return np.vstack([dp(a[:k + 1])[:-1], dp(a[k:])]) if d[k] > e else a[[0, -1]]
    k = int(np.hypot(*(p - p[0]).T).argmax()); q = np.vstack([dp(p[:k + 1])[:-1], dp(np.vstack([p[k:], p[:1]]))[:-1]]) if len(p) > 3 else p
    n = len(q); keep = [i for i in range(n) if np.hypot(*(q[i] - q[i - 1])) > .3]; q = q[keep]
    while len(q) > 3:                                     # drop points on straight walls
        a, b = np.roll(q, 1, 0), np.roll(q, -1, 0); L = np.hypot(*(b - a).T); d = np.abs((b[:, 0] - a[:, 0]) * (q[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (q[:, 0] - a[:, 0])) / np.maximum(L, 1e-6); i = int(d.argmin())
        if d[i] > .12: break
        q = np.delete(q, i, 0)
    return q if area(q) > 0 else q[::-1]
def num(v):
    m = re.match(r'\s*(\d+(\.\d+)?)', str(v or '')); return float(m[1]) if m else None
def ground(x, y):
    n = NEAR.at(x, y); return np.where(np.maximum(np.abs(x), np.abs(y)) < 480, n, CTX.at(x, y))
buildings = []; foot = []
for t, g in ways:
    b = t.get('building')
    if not b or b in ('no', 'roof', 'construction') or len(g) < 4 or not np.allclose(g[0], g[-1]) or 'location' in t and t['location'] == 'underground' or t.get('mooring') == 'ferry': continue
    p = simplify(g); ar = area(p); c = p.mean(0)
    if ar < 12 or abs(c).max() > 1250 or any(np.hypot(*(c - q)) < 2 for q in foot): continue
    foot.append(c); gz = ground(p[:, 0], p[:, 1]); lo, hi = float(gz.min()), float(gz.max()); mn, mx = p.min(0), p.max(0); st = max(1.5, (ar ** .5) / 14)
    tag = num(t.get('height')); lev = num(t.get('building:levels')); year = str(t.get('start_date', '0'))[:4]; new = year.isdigit() and int(year) > 2014; built_later = year.isdigit() and int(year) > 2020; parts = []; src = None
    P = LID.box(mn, mx) if LID.ok else np.zeros((0, 4)); P = P[inside(c + (p - c) * (1 - 1.2 / max(4., ar ** .5)), P[:, 0], P[:, 1])] if len(P) else P; roof = P[(P[:, 2] > lo + 2.4) & (P[:, 3] != 9)]
    if len(P) >= 8 and len(roof) > .55 * len(P) and not built_later:   # measured: one flat height, or a lower block with towers on it
        src = 'lidar'; z = np.sort(roof[:, 2]); base = float(z[int(len(z) * .12)]); top = float(z[int(len(z) * .97) - 1]); mid = float(np.median(z))
        if top - base < 5 or ar < 150: parts.append((mid, None))
        else:                                                 # 2 m map of the roof, cut into levels, every large level piece becomes a box along the walls
            e = np.roll(p, -1, 0) - p; e = e[np.hypot(*e.T).argmax()]; e = e / np.hypot(*e); f2 = np.array([-e[1], e[0]]); u = np.stack([(roof[:, :2] - c) @ e, (roof[:, :2] - c) @ f2], 1); cs = max(2., (ar ** .5) / 22); q0 = u.min(0); ij = ((u - q0) / cs).astype(int); w, h_ = ij.max(0) + 1; M = np.full((h_, w), np.nan); o = np.argsort(roof[:, 2]); M[ij[o, 1], ij[o, 0]] = roof[o, 2]
            miss = np.isnan(M); near_ = ND.distance_transform_edt(miss, return_distances=False, return_indices=True); M = ND.median_filter(M[tuple(near_)], 3); XX, YY = np.meshgrid(q0[0] + (np.arange(w) + .5) * cs, q0[1] + (np.arange(h_) + .5) * cs); IN = inside(p, c[0] + XX * e[0] + YY * f2[0], c[1] + XX * e[1] + YY * f2[1]); v = np.sort(M[IN]); base = float(v[int(len(v) * .12)]); n_in = IN.sum(); found = []
            for lv in np.arange(base + 4.5, top + .1, 4.5)[:40]:
                lab, k = ND.label((M > lv) & IN)
                for i in range(1, k + 1):
                    m = lab == i
                    if m.sum() < max(6, .035 * n_in): continue
                    z1 = float(np.median(M[m])); jj, ii = np.where(m); x0, x1, y0, y1 = q0[0] + ii.min() * cs, q0[0] + (ii.max() + 1) * cs, q0[1] + jj.min() * cs, q0[1] + (jj.max() + 1) * cs
                    for sd in range(4):                        # shrink loose edges
                        for _ in range(6):
                            a_, b_, c_, d_ = int(round((x0 - q0[0]) / cs)), int(round((x1 - q0[0]) / cs)), int(round((y0 - q0[1]) / cs)), int(round((y1 - q0[1]) / cs))
                            if b_ - a_ < 3 or d_ - c_ < 3: break
                            line_ = (m[c_:d_, a_], m[c_:d_, b_ - 1], m[c_, a_:b_], m[d_ - 1, a_:b_])[sd]
                            if line_.mean() > .5: break
                            if sd == 0: x0 += cs
                            elif sd == 1: x1 -= cs
                            elif sd == 2: y0 += cs
                            else: y1 -= cs
                    if (x1 - x0) * (y1 - y0) < 30 or any(abs(z1 - f_[0]) < 3.5 and x0 >= f_[1] - cs and x1 <= f_[2] + cs and y0 >= f_[3] - cs and y1 <= f_[4] + cs for f_ in found): continue
                    if z1 > base + 4: found.append((z1, x0, x1, y0, y1, m.sum() / n_in))
            if found and found[0][5] > .74: parts.append((found[0][0], None)); found = [f_ for f_ in found[1:] if f_[0] > parts[0][0] + 4]
            else: parts.append((base, None))
            for z1, x0, x1, y0, y1, _ in found[:7]: parts.append((z1, np.array([c + a_ * e + b_ * f2 for a_, b_ in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))])))
    if tag and (not parts or new): parts = [(lo + tag, None)]; src = 'map height'
    elif not parts and lev: parts = [(hi + lev * 3.7 + 1, None)]; src = 'map levels'
    elif not parts: parts = [(hi + (4.5 if ar < 120 else 8. if b in ('house', 'retail', 'shed', 'garage') else 14.5), None)]; src = 'estimate'
    i0 = len(buildings); shed = c[0] < A.get('shed_x', -1e9) and ar > 500; n = parts[0][0] - lo
    kind = 'shed' if shed else 'garage' if b == 'parking' or t.get('parking') or 'arking' in t.get('name', '') else 'home' if b in ('apartments', 'residential') else 'hotel' if b == 'hotel' else 'office'
    for j, (z, q) in enumerate(parts):
        q = p if q is None else q; z = max(z, hi + 2.6)
        if len(q) < 3: continue
        buildings.append(dict(poly=r2(q), z0=round(parts[0][0] - .4, 2) if j else round(lo - 1.2, 2), z1=round(z, 2), street=round(hi, 2), low=round(lo, 2), kind=kind, src=src, part=j, of=i0, near=bool((mx > [-HX, -HY]).all() and (mn < [HX, HY]).all()), seed=int(rng.integers(1 << 16)), old=bool(n < 32 and ar < 2600 and not new)))
print('building parts', len(buildings), 'in the detailed area', sum(b['near'] for b in buildings), {s: sum(b['src'] == s for b in buildings if b['near']) for s in ('lidar', 'map height', 'map levels', 'estimate')})

# ---------------------------------------------------------------- rasters of the detailed area
D = Grid(-HX, -HY, HX, HY, RES); road = D.new(99.)
for s in streets: D.line(road, s['pts'], s['width'] / 2)
road = np.minimum(road, 30); block = rounded(road, RES, 4.5)                       # > 0: kerb side
land = np.zeros(D.X.shape, bool); D.fill(land, COAST)
pier = D.X < A.get('seawall_x', -1e9)
for g in piers: D.fill(land, g)
shore = ND.gaussian_filter(np.clip(sdf(land, RES), -8, 8), .3 / RES)
bm = np.zeros(land.shape, bool)
for b in buildings:
    if b['near']: D.fill(bm, np.array(b['poly']))
bd = ND.distance_transform_edt(~bm) * RES; block = np.where(bm, np.maximum(block, .6), block); block = np.where(land & pier, np.maximum(block, .8), block)
kind = np.zeros((4,) + land.shape, bool)                                           # pavers, planting, wood, cobbles
for t, g in ways:
    if len(g) > 3 and np.allclose(g[0], g[-1]):
        if t.get('natural') in ('scrub', 'grassland', 'wood') or t.get('landuse') in ('flowerbed', 'grass') or t.get('man_made') == 'planter' or t.get('leisure') == 'garden': D.fill(kind[1], g)
        elif t.get('surface') in ('bricks', 'paving_stones') or t.get('highway') == 'pedestrian': D.fill(kind[0], g)
        elif t.get('surface') == 'wood': D.fill(kind[2], g)
        elif t.get('amenity') == 'parking' and t.get('parking', 'surface') == 'surface': pass
tmp = D.new(99.)
for s in streets:
    if s['kind'] == 'alley': D.line(tmp, s['pts'], 2.6)
kind[3] = (tmp < 0) & (block < .5); kind[0] |= (D.X > A.get('seawall_x', -1e9)) & (D.X < A.get('promenade_x', -1e9)); kind[2] |= pier & land & (D.Y > -165); kind[1] &= (block > .3) & (bd > .2) & land; kind[0] &= ~kind[1]; kind[2] &= ~kind[1]
lots = np.zeros(land.shape, bool)
for t, g in ways:
    if t.get('amenity') == 'parking' and t.get('parking', 'surface') == 'surface' and len(g) > 3 and np.allclose(g[0], g[-1]): D.fill(lots, g)
lots |= pier & land & (D.Y <= -165); lots &= ~bm

# heights: 1 m grid of corner points, water removed, smoothed (more on the streets)
gx, gy = np.meshgrid(np.arange(-HX, HX + 1.), np.arange(-HY, HY + 1.)); h = NEAR.at(gx, gy); bad = h < 2.2; idx = ND.distance_transform_edt(bad, return_distances=False, return_indices=True); h = h[tuple(idx)]
soft, flat = ND.gaussian_filter(h, 1.6), ND.gaussian_filter(h, 4.5); on = np.clip((5 - D.at(np.minimum(block, 9), gx, gy)) / 5, 0, 1); h = soft * (1 - on) + flat * on
band = np.clip((A.get('promenade_x', -1e9) + 6 - gx) / 10, 0, 1) if 'promenade_x' in A else 0; level = ND.gaussian_filter(np.where(gx > A.get('seawall_x', -1e9) + 3, h, A.get('deck', 4.9)), (22, 9)); h = h * (1 - band) + level * band     # the promenade is an even surface
onpier = np.clip((A.get('seawall_x', -1e9) + 4 - gx) / 6, 0, 1); h = h * (1 - onpier) + A.get('deck', 4.9) * onpier
if TILE:                                                  # bridges lie on an embankment here: even slope from end to end, falling off beside the pavement
    seg = [g for t, g in raw if t.get('bridge') == 'yes' and int(float(t.get('layer', 0))) > 0 and (np.abs(g) < 460).all(1).any()]
    while seg:
        c = seg.pop(); go = True
        while go:
            go = False
            for i, q in enumerate(seg):
                for a, b in ((q, c), (q[::-1], c)):
                    if np.hypot(*(a[0] - c[-1])) < .5: c = np.vstack([c, a[1:]]); go = True; break
                    if np.hypot(*(a[-1] - c[0])) < .5: c = np.vstack([a[:-1], c]); go = True; break
                if go: seg.pop(i); break
        L = np.r_[0, np.cumsum(np.hypot(*np.diff(c, axis=0).T))]; e = [float(NEAR.at(*c[0])), float(NEAR.at(*c[-1]))]; best = np.full(h.shape, 1e9); z = np.zeros(h.shape); w0 = max([q['width'] for q in streets if any(np.allclose(q['pts'][0], v, atol=.6) for v in c)] or [12]) / 2
        for k in range(len(c) - 1):
            u = c[k + 1] - c[k]; l = max(1e-6, float(np.hypot(*u))); t_ = np.clip(((gx - c[k][0]) * u[0] + (gy - c[k][1]) * u[1]) / l ** 2, 0, 1); d = np.hypot(gx - c[k][0] - t_ * u[0], gy - c[k][1] - t_ * u[1]); m = d < best; best[m] = d[m]; z[m] = (e[0] + (e[1] - e[0]) * (L[k] + t_ * l) / L[-1])[m]
        w = np.clip((w0 + 4 + 7 - best) / 7, 0, 1); w = w * w * (3 - 2 * w); h = h * (1 - w) + z * w; print('embankment', round(float(L[-1])), 'm', [round(v, 1) for v in e])
if TILE:                                                  # the ground meets the parts built before exactly at the shared edge; the difference fades out over 40 m
    from scene_io import Scene; order = ['n', 's', 'ne', 'e', 'se']; parts = [((0, 0), Scene())]
    for k in order[:order.index(A['name'].split('_')[1])]: q = json.load(open(os.path.join(ROOT, 'data', 'tiles', k + '.area.json'))); parts.append((q['offset'], Scene(os.path.join(ROOT, 'data', q['name'] + '.scene.json'))))
    for (ox, oy), S_ in parts:
        X0, Y0 = np.arange(-HX, HX + 1.) + OFF[0] - ox, np.arange(-HY, HY + 1.) + OFF[1] - oy; inx, iny = np.abs(X0) <= S_.HX, np.abs(Y0) <= S_.HY; ref = np.full(h.shape, np.nan)
        if inx.any() and iny.any(): ref[np.ix_(iny, inx)] = S_.H[np.ix_((Y0[iny] + S_.HY).astype(int), (X0[inx] + S_.HX).astype(int))]
        for sel, axis in ((np.s_[0, :], 0), (np.s_[-1, :], 0), (np.s_[:, 0], 1), (np.s_[:, -1], 1)):
            r = ref[sel]; ok = np.isfinite(r)
            if ok.sum() < 3: continue
            i = np.arange(len(r)); diff = np.interp(i, i[ok], (r - h[sel])[ok]); far = np.abs(np.arange(h.shape[axis]) - (0 if sel in (np.s_[0, :], np.s_[:, 0]) else h.shape[axis] - 1)); w = np.clip(1 - far / 40, 0, 1); w = w * w * (3 - 2 * w); out = np.clip(1 - np.maximum(i[ok][0] - i, i - i[ok][-1]) / 40, 0, 1)
            h += np.outer(w, diff * out) if axis == 0 else np.outer(diff * out, w); print('edge fitted to', (ox, oy), 'mean', round(float(np.abs(diff[ok]).mean()), 2), 'highest', round(float(np.abs(diff[ok]).max()), 2), 'm')
HG = lambda x, y: (lambda r: r if np.ndim(x) else float(r[0]))(ND.map_coordinates(h, [np.atleast_1d(np.asarray(y, float)) + HY, np.atleast_1d(np.asarray(x, float)) + HX], order=1, mode='nearest'))

# ---------------------------------------------------------------- crossings, stop lines, lane lines
def walk(g, step=1.):
    L = np.r_[0, np.cumsum(np.hypot(*np.diff(g, axis=0).T))]; n = max(1, int(round(L[-1] / step))); s = np.linspace(0, L[-1], n + 1); return np.stack([np.interp(s, L, g[:, 0]), np.interp(s, L, g[:, 1])], 1)
def normals(p): u = np.gradient(p, axis=0); u /= np.maximum(1e-9, np.hypot(*u.T))[:, None]; return u, np.stack([-u[:, 1], u[:, 0]], 1)
inb = lambda p, m=2: (np.abs(p[:, 0]) < HX - m) & (np.abs(p[:, 1]) < HY - m)
sig = [p for t, p in nodes if t.get('highway') == 'traffic_signals' and abs(p).max() < 330]; hubs = []
ends = [(s, e) for s in streets if s['kind'] == 'street' for e in (0, -1)]
for p in sig + [q for q in {tuple(np.round(s['pts'][e], 1)) for s, e in ends} if abs(np.array(q)).max() < 330]:   # junction centres: where streets of two directions meet
    p = np.array(p); arms = []
    for s in streets:
        if s['kind'] != 'street': continue
        d, k, q = seg_dist(p, s['pts'])
        if d < 11: v = s['pts'][k + 1] - s['pts'][k]; arms.append((v / np.hypot(*v), s))
    if any(abs(a @ b) < .6 for a, _ in arms for b, _ in arms) and not any(np.hypot(*(p - q)) < 16 for q in hubs): hubs.append(p)
cross = []
for c in crossings:
    m = c.mean(0)
    if (np.abs(m) > HALF - 3).any(): continue
    p = walk(c, .25); s = D.at(block, p[:, 0], p[:, 1]); on = np.where(s < -.25)[0]
    if len(on) < 14: continue
    a, b = p[on[0]], p[on[-1]]
    if any(np.hypot(*((a + b) / 2 - (np.array(q['a']) + q['b']) / 2)) < 2.5 for q in cross): continue
    cross.append(dict(a=r2(a), b=r2(b), width=3.0))
lines = []; stops = []
cut = [((np.array(c['a']) + c['b']) / 2, np.array(c['a']), np.array(c['b'])) for c in cross]
for s in streets:
    if s['kind'] != 'street': continue
    p = walk(s['pts']); u, n = normals(p); ok = inb(p)
    if not ok.any(): continue
    free = np.ones(len(p), bool)
    for o in streets:                                     # no paint inside junctions
        if o is s or o['kind'] != 'street': continue
        for a, b in zip(o['pts'][:-1], o['pts'][1:]):
            v = (b - a) / max(1e-6, np.hypot(*(b - a))); par = np.abs(u @ v) > .8; t = np.clip(((p - a) @ v), 0, np.hypot(*(b - a))); free &= par | (np.hypot(*(p - a - t[:, None] * v).T) > o['width'] / 2 + 1.5)
    for m, a, b in cut: free &= np.hypot(*(p - (a + np.clip(((p - a) @ (b - a)) / ((b - a) @ (b - a)), 0, 1)[:, None] * (b - a))).T) > 2.6
    lane = min(3.4, s['width'] / s['lanes']); park = (s['width'] - lane * s['lanes']) / 2; s['lane'] = round(lane, 2); s['park'] = round(park, 2)
    marks = [(-s['width'] / 2 + park + lane * k, 'dash') for k in range(1, s['lanes'])] if s['oneway'] else [(0, 'double')] + [(q * lane * k, 'dash') for k in range(1, s['lanes'] // 2) for q in (-1, 1)]
    if park > 1.6: marks += [(q * (s['width'] / 2 - park), 'edge') for q in (-1, 1)]
    for off, typ in marks:
        q = p + n * off; run = []
        for i in range(len(p) + 1):
            if i < len(p) and ok[i] and free[i]: run.append(i); continue
            if len(run) > 4: lines.append(dict(type=typ, pts=r2(q[run])))
            run = []
for c in cross:                                           # a stop line on the side where the traffic comes from
    a, b = np.array(c['a']), np.array(c['b']); m = (a + b) / 2; best = None
    for s in streets:
        if s['kind'] == 'street':
            d, k, q = seg_dist(m, s['pts']); v = s['pts'][k + 1] - s['pts'][k]; v = v / max(1e-6, np.hypot(*v))
            if abs(v @ (b - a)) / np.hypot(*(b - a)) < .4 and (best is None or d < best[0]): best = (d, s, v)
    hub = min(hubs, key=lambda q: np.hypot(*(q - m))) if hubs else None
    if best is None or best[0] > 9 or hub is None or np.hypot(*(hub - m)) > 26: continue
    _, s, v = best; to = 1 if (hub - m) @ v > 0 else -1; e = (b - a) / np.hypot(*(b - a)); right = np.array([v[1], -v[0]]) * to
    if s['oneway'] and to < 0: continue
    a2, b2 = (a, b) if e @ right > 0 else (b, a)
    if not s['oneway']: a2 = m
    back = -v * to * 3.1; stops.append(dict(a=r2(a2 + back), b=r2(b2 + back)))
print('hubs', len(hubs), 'crossings', len(cross), 'stop lines', len(stops), 'line runs', len(lines))

# ---------------------------------------------------------------- kerb contours (also used for street furniture and for the robot export)
def contours(m, level, g):
    """Marching squares with joined segments. Returns lists of points; the higher side is on the left."""
    v = m - level; a = v > 0; seg = {}; H, W = v.shape
    code = a[:-1, :-1] * 1 + a[:-1, 1:] * 2 + a[1:, 1:] * 4 + a[1:, :-1] * 8; ys, xs = np.nonzero((code > 0) & (code < 15)); T = {1: [(0, 3)], 2: [(1, 0)], 3: [(1, 3)], 4: [(2, 1)], 5: [(0, 3), (2, 1)], 6: [(2, 0)], 7: [(2, 3)], 8: [(3, 2)], 9: [(0, 2)], 10: [(1, 0), (3, 2)], 11: [(1, 2)], 12: [(3, 1)], 13: [(0, 1)], 14: [(3, 0)]}
    def pt(e): (i, j), ax = e; p, q = (v[j, i], v[j, i + 1]) if ax == 0 else (v[j, i], v[j + 1, i]); t = p / (p - q); return (g.x0 + (i + .5 + (t if ax == 0 else 0)) * g.r, g.y0 + (j + .5 + (t if ax else 0)) * g.r)
    for y, x in zip(ys.tolist(), xs.tolist()):
        E = (((x, y), 0), ((x + 1, y), 1), ((x, y + 1), 0), ((x, y), 1))
        for p, q in T[int(code[y, x])]: seg[(E[p][0], E[p][1])] = (E[q][0], E[q][1])
    out = []; heads = set(seg) - set(seg.values())
    for start in list(heads) + list(seg):
        if start not in seg: continue
        k = start; run = [k]
        while k in seg: k = seg.pop(k); run.append(k)
        out.append(np.array([pt((e[0], e[1])) for e in run]))
    return out
lim = np.minimum(block, shore * 9); CS = Grid(-HX, -HY, HX, HY, .5); half = lambda m: m[:m.shape[0] // 2 * 2, :m.shape[1] // 2 * 2].reshape(m.shape[0] // 2, 2, -1, 2).mean((1, 3)); b5 = half(np.clip(block, -9, 30)); s5 = half(shore)
def thin(c, e): 
    def dp(a):
        if len(a) < 3: return a
        u = a[-1] - a[0]; L = np.hypot(*u); d = np.abs(u[0] * (a[:, 1] - a[0, 1]) - u[1] * (a[:, 0] - a[0, 0])) / L if L > .5 else np.hypot(*(a - a[0]).T); k = int(d.argmax()); return np.vstack([dp(a[:k + 1])[:-1], dp(a[k:])]) if d[k] > e and 0 < k < len(a) - 1 else a[[0, -1]]
    return dp(c)
kerbs = [c for c in contours(b5, 0, CS) if len(c) > 6]; shoreline = [c for c in contours(s5, 0, CS) if len(c) > 6]
print('kerb loops', len(kerbs), 'shore loops', len(shoreline))

# ---------------------------------------------------------------- street furniture. "src": map = mapped position, made = placed by us
things = []; taken = {}
def put(typ, p, yaw=0., src='made', gap=1.2, **k):
    p = np.asarray(p, float); c = (int(p[0] // 4), int(p[1] // 4))
    if abs(p[0]) > HX - 1 or abs(p[1]) > HY - 1: return False
    if gap and any(np.hypot(p[0] - q[0], p[1] - q[1]) < max(gap, q[2]) for i in (-1, 0, 1) for j in (-1, 0, 1) for q in taken.get((c[0] + i, c[1] + j), ())): return False
    if D.at(shore, *p) < .6 or D.at(bd, *p) < (.5 if typ != 'tree' else 1.6) or D.at(block, *p) < .3: return False
    taken.setdefault(c, []).append((p[0], p[1], gap)); things.append(dict(t=typ, p=r2([*p, HG(*p) + .15]), r=round(float(yaw), 2), src=src, **k)); return True
blockc = np.clip(block, -9, 9)
def face(p):                                              # direction towards the road
    e = .6; g = np.array([D.at(blockc, p[0] + e, p[1]) - D.at(blockc, p[0] - e, p[1]), D.at(blockc, p[0], p[1] + e) - D.at(blockc, p[0], p[1] - e)]); return math.atan2(-g[1], -g[0])
SMALL = {('emergency', 'fire_hydrant'): 'hydrant', ('highway', 'street_lamp'): 'lamp', ('amenity', 'waste_basket'): 'bin', ('amenity', 'bench'): 'bench', ('amenity', 'bicycle_parking'): 'bikerack', ('barrier', 'bollard'): 'bollard', ('natural', 'tree'): 'tree'}
for t, p in nodes:
    for (k, v), typ in SMALL.items():
        if t.get(k) == v and (np.abs(p) < HALF).all(): put(typ, p, face(p), 'map', .5, **({'s': round(float(rng.uniform(.75, 1.15)), 2)} if typ == 'tree' else {}))
signals = []
for i, hb in enumerate(hubs):                             # signal posts: one for every approach, on the far right corner
    arms = []
    for s in streets:
        if s['kind'] != 'street': continue
        d, k, q = seg_dist(hb, s['pts'])
        if d > 11: continue
        for sg in ((1,) if s['oneway'] else (1, -1)):
            w = walk(s['pts'], 1.); j = int(np.hypot(*(w - hb).T).argmin()); jb = j - 14 * sg
            if 0 <= jb < len(w): v = w[j] - w[jb]; v = v / np.hypot(*v)
            else: continue                                # nothing comes from there
            if not any(v @ a[0] > .8 for a in arms): arms.append((v, s))
    if (np.abs(hb) > HALF - 8).any(): continue
    for v, s in arms:
        right = np.array([v[1], -v[0]]); best = None
        for f in np.arange(5, 16, .5):
            for r in np.arange(3, 15, .5):
                p = hb + v * f + right * r; b = D.at(block, *p)
                if .6 < b < 1.3 and (best is None or f + r < best[0]): best = (f + r, p, r)
        if best: put('signal', best[1], math.atan2(v[1], v[0]), 'made', 1., hub=i, arm=round(float(min(best[2] - 1, 8)), 2), phase=int(abs(v[1]) > abs(v[0])))
    signals.append(dict(p=r2(hb), id=i))
drives = [np.array(p) for t, p in nodes if t.get('kerb') == 'lowered' and (np.abs(p) < HALF).all()]
b1 = np.clip(block, -9, 30); order = 0
for c in contours(half(b1), .75, CS):
    L = np.r_[0, np.cumsum(np.hypot(*np.diff(c, axis=0).T))]
    if L[-1] < 25: continue
    at = lambda s: np.array([np.interp(s, L, c[:, 0]), np.interp(s, L, c[:, 1])]); far = lambda p: min([np.hypot(*(p - m)) for m, _, _ in cut] + [99])
    for s in np.arange(6, L[-1], 1.):
        p = at(s)
        if (np.abs(p) > HALF - 2).any() or D.at(shore, *p) < 1.5: continue
        fc = face(p); k = int(s); d = far(p)
        if k % 27 == 0 and d > 5: put('lamp', p, fc, gap=2)
        elif k % 9 == 4 and d > 9 and D.at(bd, *p) > 2.6: put('tree', p + .25 * np.array([-math.cos(fc), -math.sin(fc)]), fc, gap=2.2, s=round(float(rng.uniform(.7, 1.1)), 2)) if rng.random() < .8 else None
        elif k % 90 == 40: put('hydrant', p, fc)
        elif k % 37 == 20 and d > 7: put('meter', p, fc)
        elif k % 58 == 30: put('bin', p, fc)
        elif k % 71 == 50: put('bikerack', p + .3 * np.array([-math.cos(fc), -math.sin(fc)]), fc, n=int(rng.integers(0, 4)), gap=2)
        elif k % 83 == 66: put('bench', p + .5 * np.array([-math.cos(fc), -math.sin(fc)]), fc + math.pi, gap=2)
        elif k % 97 == 12: put('cabinet', p, fc)
        elif k % 61 == 9 and d > 6: put('sign', p, fc)
        elif k % 120 == 77: put('newsbox', p, fc)
sx = A.get('seawall_x')
if sx is not None:                                        # promenade: planters, benches towards the water, low lamps along the rail
    for y in np.arange(-HY + 6, HY - 4, 1.):
        k = int(y + HY); p = np.array([sx + 2.2, y])
        if D.at(shore, sx - 3, y) > 0: continue
        if k % 18 == 0: put('raillamp', p - [1.2, 0], math.pi, gap=1)
        elif k % 18 == 9: put('bench', p + [1.6, 0], math.pi, gap=2)
flat_things = []                                          # lids and drains in the ground
for s in streets:
    if s['kind'] != 'street': continue
    p = walk(s['pts'], 1.); u, n = normals(p)
    for i in range(7, len(p), 23):
        if (np.abs(p[i]) < HALF - 3).all() and D.at(shore, *p[i]) > 2: q = p[i] + n[i] * rng.uniform(-.3, .3) * s['width']; flat_things.append(['manhole', *r2(q), round(float(rng.uniform(0, 3)), 2)])
for c in kerbs:
    L = np.r_[0, np.cumsum(np.hypot(*np.diff(c, axis=0).T))]
    for s in np.arange(9, L[-1], 31): p = np.array([np.interp(s, L, c[:, 0]), np.interp(s, L, c[:, 1])]); f = face(p); flat_things.append(['drain', *r2(p + .32 * np.array([math.cos(f), math.sin(f)])), round(f, 2)]) if (np.abs(p) < HALF - 2).all() and D.at(shore, *p) > 2 else None
cars = []
for s in streets:                                         # parked cars in the parking lanes
    if s['kind'] != 'street' or s.get('park', 0) < 1.7: continue
    p = walk(s['pts'], 1.); u, n = normals(p)
    for side in (-1, 1):
        i = 4
        while i < len(p) - 3:
            q = p[i] + n[i] * side * (s['width'] / 2 - 1.12); nearx = min([np.hypot(*(q - m)) for m, _, _ in cut] + [np.hypot(*(q - hb)) * .6 for hb in hubs] + [99])
            if inb(q[None])[0] and nearx > 9.5 and D.at(block, *q) < -.7 and D.at(shore, *q) > 3 and rng.random() < .74:
                fw = u[i] if s['oneway'] or side < 0 else -u[i]; cars.append(dict(p=r2([*q, HG(*q)]), r=round(math.atan2(fw[1], fw[0]) + float(rng.normal(0, .012)), 3), k=str(rng.choice(['sedan', 'suv', 'hatch', 'van', 'pickup'], p=[.32, .33, .2, .08, .07])), c=int(rng.integers(12))))
            i += 6 + int(rng.random() < .3)
from collections import Counter
print('things', dict(Counter(t['t'] + ('*' if t['src'] == 'map' else '') for t in things)), 'lids', len(flat_things), 'parked', len(cars))

stairs = []
for t, g in ways:                                         # outdoor stairs: centre line and width; heights come from the ground
    if t.get('highway') == 'steps' and 'tunnel' not in t and t.get('indoor') != 'yes' and int(float(t.get('layer', 0))) <= 0 and inb(g, 4).all():
        z = [HG(*g[0]), HG(*g[-1])]; m = g.mean(0)
        if abs(z[1] - z[0]) > .5 and D.at(bd, *m) > .4 and D.at(block, *m) > .3: stairs.append(dict(pts=r2(g if z[1] > z[0] else g[::-1]), width=float(num(t.get('width')) or 3.2)))
print('stairs', len(stairs))
# ---------------------------------------------------------------- wide surroundings: 4 m map of streets and land, 10 m heights
WS = 1200; C = Grid(-WS, -WS, WS, WS, 2.); wr = C.new(99.)
for s in streets: C.line(wr, s['pts'], s['width'] / 2, 12)
wl = np.zeros(wr.shape, bool); C.fill(wl, COAST); wb = np.zeros(wr.shape, bool)
for g in piers: C.fill(wl, g)
cx, cy = np.meshgrid(np.arange(-WS, WS + 1, 10.), np.arange(-WS, WS + 1, 10.)); ch = CTX.at(cx, cy); bad = ch < 2; ch = ch[tuple(ND.distance_transform_edt(bad, return_distances=False, return_indices=True))]; ch = ND.gaussian_filter(ch, .8)

# ---------------------------------------------------------------- sky visibility in a 5 x 5 x 4 m lattice: how much sky light reaches a point, for upward and for sideways faces
R = 2.5; T = Grid(-HX - 260, -HY - 260, HX + 260, HY + 260, R); top = np.where((np.abs(T.X) < HX) & (np.abs(T.Y) < HY), HG(T.X, T.Y), np.maximum(CTX.at(T.X, T.Y), WATER)); wat = (T.X < (sx or -1e9)) & (CTX.at(T.X, T.Y) < 2); top[wat] = WATER; base = top.copy()
for b in buildings:
    q = np.array(b['poly']); m = np.zeros(top.shape, bool); T.fill(m, q); top[m] = np.maximum(top[m], b['z1'])
VX, VZ = 5., 4.; nx, ny, nz = int(2 * HX / VX), int(2 * HY / VX), 56; vx, vy = np.meshgrid(-HX + (np.arange(nx) + .5) * VX, -HY + (np.arange(ny) + .5) * VX); vol = np.zeros((nz, ny, nx, 4), np.float32); rad = np.array([2.5, 5, 8, 12, 17, 23, 30, 40, 53, 70, 95, 130, 180, 240]); AZ = 20
near = lambda x, y: top[np.clip(((y - T.y0) / R).astype(int), 0, T.h - 1), np.clip(((x - T.x0) / R).astype(int), 0, T.w - 1)]
rays = [[near(vx + math.cos(a) * r, vy + math.sin(a) * r) for r in rad] for a in np.arange(AZ) * 2 * math.pi / AZ]; here = near(vx, vy)
for k in range(nz):
    z = (k + .5) * VZ
    for i, ray in enumerate(rays):
        a = i * 2 * math.pi / AZ; el = np.zeros(vx.shape)
        for r, t in zip(rad, ray): el = np.maximum(el, np.arctan2(t - z, r))
        el = np.clip(el, 0, math.pi / 2); up = np.cos(el) ** 2; side = (math.pi / 2 - el - np.sin(el) * np.cos(el)) / (math.pi / 2)
        vol[k, ..., 0] += up / AZ; vol[k, ..., 1] += side / AZ; vol[k, ..., 2] += 2 * side * math.cos(a) / AZ; vol[k, ..., 3] += 2 * side * math.sin(a) / AZ
    solid = here > z                                       # cells inside a building take the value of the closest free cell
    if solid.any() and not solid.all(): ix = ND.distance_transform_edt(solid, return_distances=False, return_indices=True); vol[k] = vol[k][tuple(ix)]
print('mean sky visibility at 2 m', vol[0, ..., 0].mean().round(3))

# ---------------------------------------------------------------- write
if TILE:                                                  # a house on the border belongs to one tile only: first the first square, then the tiles in this order
    order = ['', 'n', 's', 'ne', 'e', 'se']; me = A['name'].split('_')[1]; boxes = [((0, 0), (300, 300))] + [(a['offset'], a['half']) for a in (json.load(open(os.path.join(ROOT, 'data', 'tiles', k + '.area.json'))) for k in order[1:order.index(me)])]; keep = []
    for i, b in enumerate(buildings):
        q = np.array(buildings[b['of']]['poly']) + OFF; b['mine'] = buildings[b['of']]['near'] and not any((q.max(0) > np.array(o) - h).all() and (q.min(0) < np.array(o) + h).all() for o, h in boxes)
        if b['mine']: keep.append(i)
    new = {k: j for j, k in enumerate(keep)}; buildings = [{**{k: v for k, v in buildings[i].items() if k != 'mine'}, 'near': True, 'of': new[buildings[i]['of']]} for i in keep]; print('houses of this tile', len(buildings))
def pack(a): return base64.b64encode(zlib.compress(np.ascontiguousarray(a).tobytes(), 9)).decode()
u8 = lambda a: np.clip(np.round(a), 0, 255).astype(np.uint8)
blur = lambda m: ND.gaussian_filter(m.astype(np.float32), .8) * 255
masks = np.stack([u8(128 + np.clip(block, -6, 6) * 127 / 6), u8(128 + np.clip(shore, -6, 6) * 127 / 6), u8(np.clip(bd, 0, 8) * 255 / 8), u8(blur(lots))], -1); kinds = np.stack([u8(blur(k)) for k in kind], -1)[::2, ::2]
scene = dict(
    about='City scene. Metres. x across the avenues (uphill), y along the shore, z up; z = 0 is NAVD88 zero. Approximation, not a survey.',
    licence='This file is a database derived from OpenStreetMap, © OpenStreetMap contributors, available under the Open Database License 1.0 (https://opendatacommons.org/licenses/odbl/1-0/). Ground and roof heights: U.S. Geological Survey, 3D Elevation Program (public domain).',
    name=A['name'], origin=dict(lat=A['lat'], lon=A['lon'], angle_deg=A['angle']), half=[HX, HY], water=WATER, seawall_x=sx, kerb=.15,
    height=dict(step=1, w=gx.shape[1], h=gx.shape[0], scale=.01, offset=-10, type='uint16', data=pack(np.round((h + 10) * 100).astype('<u2'))),
    masks=dict(step=RES, w=D.w, h=D.h, type='uint8x4', channels=['kerb distance (value-128)*6/127 m, + = sidewalk', 'shore distance, + = land', 'distance to a building, *8/255 m', 'car park asphalt'], data=pack(masks)),
    kinds=dict(step=RES * 2, w=kinds.shape[1], h=kinds.shape[0], type='uint8x4', channels=['pavers', 'planting', 'wood deck', 'cobbles'], data=pack(kinds)),
    sky=dict(cell=[VX, VX, VZ], size=[nx, ny, nz], type='uint8x4', channels=['upward', 'sideways mean', 'sideways x (v-128)/127', 'sideways y'], data=pack(np.concatenate([u8(vol[..., :2] * 255), u8(128 + vol[..., 2:] * 127)], -1))),
    wide=dict(half=WS, height=dict(step=10, w=cx.shape[1], h=cx.shape[0], scale=.01, offset=-10, type='uint16', data=pack(np.round((ch + 10) * 100).astype('<u2'))), masks=dict(step=2, w=C.w, h=C.h, type='uint8x2', channels=['kerb distance (v-128)*12/127', 'land'], data=pack(np.stack([u8(128 + np.clip(wr, -12, 12) * 127 / 12), u8(wl * 255)], -1)))),
    streets=[{**s, 'pts': r2(s['pts'])} for s in streets if abs(s['pts']).max(1).min() < 1200], crossings=cross, stop_lines=stops, lane_lines=lines, junctions=signals,
    kerbs=[r2(thin(c, .06)) for c in kerbs], shoreline=[r2(thin(c, .1)) for c in shoreline], piers=[r2(simplify(g)) for g in piers if abs(g.mean(0)).max() < 420], floats=[r2(simplify(g)) for g in floats if abs(g.mean(0)).max() < 420],
    stairs=stairs, buildings=buildings, things=things, lids=flat_things, parked=cars)
out = os.path.join(ROOT, 'data', A['name'] + '.scene.json'); json.dump(scene, open(out + '.part', 'w', encoding='utf-8'), separators=(',', ':'), ensure_ascii=False); os.replace(out + '.part', out)
print('wrote', out, round(os.path.getsize(out) / 1e6, 2), 'MB', {k: round(len(json.dumps(v)) / 1e6, 2) for k, v in scene.items() if len(json.dumps(v)) > 5e4})
# overview picture for checking
v = np.zeros(land.shape + (3,), np.uint8); v[...] = (28, 60, 80); v[land] = (150, 145, 135); v[land & (block < 0)] = (70, 70, 74); v[kind[0]] = (170, 130, 110); v[kind[2]] = (150, 110, 70); v[kind[1]] = (70, 120, 60); v[lots & land] = (95, 95, 95); v[kind[3]] = (120, 90, 90); v[bm] = (205, 190, 160)
from PIL import ImageDraw
im = Image.fromarray(v[::-1][::2, ::2].copy()); d = ImageDraw.Draw(im); q = lambda p: [((a + HX) * 2, (HY - b) * 2) for a, b in p]
for l in lines: d.line(q(l['pts']), fill=(240, 220, 90) if l['type'] == 'double' else (230, 230, 230))
for c in cross: d.line(q([c['a'], c['b']]), fill=(255, 255, 255), width=4)
for s in stops: d.line(q([s['a'], s['b']]), fill=(255, 80, 80), width=2)
for t in things: x, y = q([t['p'][:2]])[0]; d.ellipse([x - 2, y - 2, x + 2, y + 2], fill=dict(tree=(40, 170, 40), lamp=(255, 200, 0), signal=(255, 0, 0)).get(t['t'], (90, 90, 255)))
for c in cars: x, y = q([c['p'][:2]])[0]; d.rectangle([x - 2, y - 2, x + 2, y + 2], fill=(0, 200, 220))
im.save(os.path.join(ROOT, 'data', 'raw', f"overview_{A['name']}.png"))
