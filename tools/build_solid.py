"""Geometry v1: the solid world in one file, data/seattle_v1.solid.npz (format: robot/README.md).
Input: the scene file (ground, kerbs, houses, lanes) and data/raw/solids.json, the placements that the viewer itself uses.
Concepts used: ear clipping and merging of triangles into convex pieces (Hertel and Mehlhorn), convex hulls."""
import json, math, os, sys
import numpy as np
from scipy.spatial import ConvexHull
from scene_io import Scene, ROOT, raster
TILE = sys.argv[1] if len(sys.argv) > 1 else ''              # a tile of the larger area: n, s, ne, e, se (no lanes, no far houses)
S = Scene(os.path.join(ROOT, 'data', f'tile_{TILE}.scene.json') if TILE else None); d = S.d; J = json.load(open(os.path.join(ROOT, 'data', 'raw', f'solids_{TILE}.json' if TILE else 'solids.json'))); LN = json.load(open(os.path.join(ROOT, 'data', 'lanes.json')))
if TILE: LN = dict(LN, lanes=[]); OFF = json.load(open(os.path.join(ROOT, 'data', 'tiles', TILE + '.area.json')))['offset']
KIND = ['building', 'parapet', 'building_part', 'awning', 'far_building', 'kerb', 'stairs', 'handrail', 'rail_post', 'rail_panel', 'lamp', 'raillamp', 'signal', 'hydrant', 'bin', 'meter', 'bench', 'bikerack', 'bollard', 'cabinet', 'sign', 'newsbox', 'bike', 'cafe', 'planter', 'roof_unit', 'board', 'parcels', 'crates', 'car', 'tree_trunk', 'tree_crown', 'wire', 'pile', 'float', 'boat']; KI = {k: i for i, k in enumerate(KIND)}
prim, cvx, obj = [], [], []; BOX, CYL, CAP, ELL = range(4)
def quat(R):
    R = np.asarray(R, float); K = np.array([[R[0, 0] - R[1, 1] - R[2, 2], 0, 0, 0], [R[0, 1] + R[1, 0], R[1, 1] - R[0, 0] - R[2, 2], 0, 0], [R[0, 2] + R[2, 0], R[1, 2] + R[2, 1], R[2, 2] - R[0, 0] - R[1, 1], 0], [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1], R[0, 0] + R[1, 1] + R[2, 2]]]) / 3
    q = np.linalg.eigh(K)[1][:, -1]; q = q[[3, 0, 1, 2]]; return q if q[0] >= 0 else -q
def add(t, k, pos, size, R=np.eye(3)): prim.append((t, KI[k], len(obj) - 1, *pos, *quat(R), *size))
def new(k, pos, yaw=0.): obj.append((KI[k], *pos, yaw))
def seg(k, a, b, r):
    a, b = np.array(a, float), np.array(b, float); v = b - a; l = np.hypot(*v[:2]); L = np.linalg.norm(v)
    if L < 1e-3: return
    z = v / L; x = np.array([-v[1], v[0], 0]) / l if l > 1e-6 else np.array([1., 0, 0]); add(CAP, k, (a + b) / 2, (r, L / 2, 0), np.c_[x, np.cross(z, x), z])
def area(P): x, y = P[:, 0], P[:, 1]; return .5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))
cr = lambda a, b, c: (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
def convex(P):
    """splits a simple polygon into convex ones"""
    P = np.array(P, float); P = P[np.hypot(*(P - np.roll(P, 1, 0)).T) > .02]
    if len(P) < 3: return []
    if area(P) < 0: P = P[::-1]
    n = len(P); I = list(range(n)); T = []; guard = 0
    while len(I) > 3 and guard < 5000:
        guard += 1; done = False
        for k in range(len(I)):
            a, b, c = P[I[k - 1]], P[I[k]], P[I[(k + 1) % len(I)]]; s = cr(a, b, c)
            if s < -1e-9: continue
            if s > 1e-9 and any(cr(a, b, P[j]) > 1e-9 and cr(b, c, P[j]) > 1e-9 and cr(c, a, P[j]) > 1e-9 for j in I if j not in (I[k - 1], I[k], I[(k + 1) % len(I)])): continue
            if s > 1e-9: T.append([I[k - 1], I[k], I[(k + 1) % len(I)]])
            I.pop(k); done = True; break
        if not done: break
    if len(I) >= 3: T.append(I)
    merged = True
    while merged:
        merged = False
        for i in range(len(T)):
            for j in range(i + 1, len(T)):
                e = [(k, m) for k in range(len(T[i])) for m in range(len(T[j])) if T[i][k] == T[j][(m + 1) % len(T[j])] and T[i][(k + 1) % len(T[i])] == T[j][m]]
                if not e: continue
                k, m = e[0]; A = T[i][k + 1:] + T[i][:k + 1]; B = T[j][m + 1:] + T[j][:m + 1]; Q = A[:-1] + B[:-1]      # A runs b..a, B runs a..b
                if len(set(Q)) == len(Q) and all(cr(P[Q[z - 1]], P[Q[z]], P[Q[(z + 1) % len(Q)]]) > -1e-6 for z in range(len(Q))): T[i] = Q; T.pop(j); merged = True; break
            if merged: break
    return [P[t] for t in T]
def prism(k, P, z0, top):
    """top: a height or a function of (x, y)"""
    P = np.array(P, float); f = top if callable(top) else (lambda x, y: top); z = np.array([f(*p) for p in P])
    if len(P) == 4 and np.ptp(z) < 1e-6:
        u, v = P[1] - P[0], P[3] - P[0]; a, b = np.hypot(*u), np.hypot(*v)
        if np.hypot(*(P[2] - P[1] - v)) < .02 and abs(u @ v) < .01 * a * b and min(a, b) > .01: ux = u / a; add(BOX, k, (*P.mean(0), (z0 + z[0]) / 2), (a / 2, b / 2, (z[0] - z0) / 2), np.array([[ux[0], -ux[1], 0], [ux[1], ux[0], 0], [0, 0, 1]])); return
    cvx.append((KI[k], len(obj) - 1, np.r_[np.c_[P, np.full(len(P), z0)], np.c_[P, z]]))
def cut(P, a, b, c):
    o = []
    for i in range(len(P)):
        p, q = P[i], P[(i + 1) % len(P)]; u, v = p[0] * a + p[1] * b + c, q[0] * a + q[1] * b + c
        if u >= 0: o.append(p)
        if (u >= 0) != (v >= 0): t = u / (u - v); o.append([p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t])
    return o
def ring(P, r):                                           # the outline moved outwards by r, as in js/buildings.js
    n = len(P); o = []
    for i in range(n):
        u, v = P[i] - P[i - 1], P[(i + 1) % n] - P[i]; u, v = u / max(np.hypot(*u), 1e-9), v / max(np.hypot(*v), 1e-9); m = np.array([u[1] + v[1], -u[0] - v[0]]); o.append(P[i] + m * r * 2 / max(.7, m @ m))
    return np.array(o)
# houses
low = 0
for B, e in zip(d['buildings'], J['parts']):
    P = np.array(B['poly'], float); P = P if area(P) > 0 else P[::-1]; near = bool(B.get('near')); k = 'building' if near else 'far_building'; z0 = B['z0'] if B.get('part') else B['low'] - 1.5; new(k, (*P.mean(0), z0)); g = e['gable']
    if g:
        for s in (1, -1):
            Q = cut(P.tolist(), g['ty'] * s, -g['tx'] * s, g['vm'] * s)
            for C in convex(Q) if len(Q) > 2 else []: prism(k, C, z0, lambda x, y: g['eave'] + (B['z1'] - g['eave']) * max(0, 1 - abs(-x * g['ty'] + y * g['tx'] - g['vm']) / g['hw']) + .12)
            Q = cut(ring(P, .45).tolist(), g['ty'] * s, -g['tx'] * s, g['vm'] * s); f = lambda x, y: g['eave'] + (B['z1'] - g['eave']) * max(0, 1 - abs(-x * g['ty'] + y * g['tx'] - g['vm']) / g['hw'])
            for C in convex(Q) if near and len(Q) > 2 else []: C = np.array(C); z = np.array([f(*p) for p in C]); cvx.append((KI[k], len(obj) - 1, np.r_[np.c_[C, z - .2], np.c_[C, z + .13]]))      # eaves
        continue
    top = B['z1'] - (.85 if e['parapet'] else 0)
    for C in convex(P): prism(k, C, z0, top)
    if e['parapet']:
        for i in range(len(P)):
            a, b = P[i], P[(i + 1) % len(P)]; l = np.hypot(*(b - a))
            if l > .1: t = (b - a) / l; m = np.array([-t[1], t[0]]) * .32; prism('parapet', [a, b, b + m, a + m], top - .1, B['z1'] + .06)
            if l > .1 and B.get('old') and not B.get('part'): O = np.array([a, b]) - m * 1.31; e = t * .4; prism('parapet', [O[0] - e, O[1] + e, b + e, a - e], B['z1'] - .5, B['z1'] + .06)      # cornice
def big(w, dd, h, near): s = sorted((w, dd, h)); return s[2] >= 2 if not near else s[2] >= 1.2 or s[2] >= .5 and s[1] >= .15
kept = 0; new('building_part', (0, 0, 0))
for q in J['boxes']:
    if isinstance(q[0], list):
        p = np.array(q); u = p[3] - p[0]; v = p[1] - p[0]; a, b = np.linalg.norm(u), np.linalg.norm(v); n = np.cross(u / a, v / b); add(BOX, 'awning', p.mean(0), (a / 2, b / 2, .02), np.c_[u / a, v / b, n]); continue
    P = np.array(q[2:]).reshape(-1, 2); near = abs(P).max() < 305
    if len(P) != 4: c = P.mean(0); r = float(np.hypot(*(P - c).T).max()); add(CYL, 'building_part', (*c, (q[0] + q[1]) / 2), (r, (q[1] - q[0]) / 2, 0)) if r > .5 else None; continue
    w, dd = np.hypot(*(P[1] - P[0])), np.hypot(*(P[2] - P[1]))
    if big(w, dd, q[1] - q[0], near) and min(w, dd, q[1] - q[0]) > .008: prism('building_part', P, q[0], q[1]); kept += 1
# street objects, in the frame of each object: +x points to the road
C = lambda k, x, y, z0, z1, r: (CYL, k, (x, y, (z0 + z1) / 2), (r, (z1 - z0) / 2, 0)); X = lambda k, x0, x1, y0, y1, z0, z1: (BOX, k, ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), ((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2)); L_ = lambda k, a, b, r: (CAP, k, a, b, r)
def shapes(k, w, e):
    if k == 'lamp': return [C(k, 0, 0, 0, 1, .13), C(k, 0, 0, 1, 8.7, .08), L_(k, (0, 0, 8.7), (.6, 0, 9.), .04), L_(k, (.6, 0, 9.), (2.3, 0, 9.12), .034), X(k, 2.19, 2.91, -.135, .135, 9.04, 9.17), L_(k, (0, 0, 4.2), (-.6, 0, 4.43), .026), C(k, -.62, 0, 3.94, 4.42, .15)]
    if k == 'raillamp': return [C(k, 0, 0, 0, 3.2, .055), C(k, 0, 0, 3.2, 3.62, .14)]
    if k == 'signal':
        a = max(2, math.floor(w['arm'] + .5)); H = lambda x, y, z: X(k, x - .2, x + .095, y - .18, y + .18, z - .53, z + .53); return [C(k, 0, 0, 0, 5.9, .12), L_(k, (0, 0, 5.5), (0, a / 2, 5.75), .066), L_(k, (0, a / 2, 5.75), (0, a, 5.85), .052), H(0, a - .3, 5.35), H(-.05, -.32, 3.3), X(k, -.03, .13, -.37, .05, 2.35, 2.8)] + ([H(0, a - 3.4, 5.25)] if a > 4 else [])
    if k == 'hydrant': return [C(k, 0, 0, 0, .75, .12), L_(k, (0, -.18, .4), (0, .18, .4), .055)]
    if k == 'bin': return [C(k, 0, 0, 0, .93, .31), C(k, 0, 0, .93, .985, .16)]
    if k == 'meter': return [C(k, 0, 0, 0, 1.15, .032), X(k, -.07, .07, -.085, .085, 1.15, 1.5)]
    if k == 'bench': return [X(k, -.19, .255, -.9, .9, .43, .465), X(k, -.36, -.24, -.9, .9, .56, .9)] + [X(k, -.24, .24, y - .02, y + .02, 0, .43) for y in (-.75, .75)]
    if k == 'bikerack': return [L_(k, (0, -.32, 0), (0, -.32, .72), .025), L_(k, (0, .32, 0), (0, .32, .72), .025), L_(k, (0, -.22, .82), (0, .22, .82), .025), L_(k, (0, -.32, .72), (0, -.22, .82), .025), L_(k, (0, .32, .72), (0, .22, .82), .025)]
    if k == 'bollard': return [C(k, 0, 0, 0, .97, .09)]
    if k == 'cabinet': return [X(k, -.31, .31, -.56, .56, 0, .1), X(k, -.27, .27, -.51, .51, .1, 1.39)]
    if k == 'sign': return [C(k, 0, 0, 0, 2.75, .03), X(k, .03, .043, -.21, .21, 2.05, 2.65)]
    if k == 'newsbox': return [X(k, -.2, .22, y - .225, y + .225, .28, 1.05) for y in (-.5, 0, .5)] + [X(k, -.15, .15, y - .17, y + .17, 0, .28) for y in (-.5, 0, .5)]
    if k == 'bike': return [X(k, x - .34, x + .34, -.02, .02, .0, .68) for x in (-.52, .52)] + [X(k, -.25, .4, -.03, .03, .3, .95), X(k, .34, .42, -.29, .29, .98, 1.05)]
    if k == 'pile': return [C(k, 0, 0, -9, 0, .167)]
    if k == 'boat':
        lo, hi = w['lo'], w['hi']; o = [X(k, lo[0], hi[0] * .55, lo[1] * .9, hi[1] * .9, -.4, .95), X(k, hi[0] * .55, hi[0] * .95, lo[1] * .5, hi[1] * .5, -.2, 1.1)]
        return o + ([X(k, -1.7, 2.1, -.8, .8, .9, 1.45), C(k, .9, 0, .9, 14.5, .06), L_(k, (.8, 0, 2.3), (-3.9, 0, 2.38), .13)] if hi[2] > 9 else [X(k, -1.5, 2.1, -.95, .95, .9, 2.4)])
    lo, hi = w['lo'], w['hi']; return [X(k, lo[0], hi[0], lo[1], hi[1], max(lo[2], -.02), hi[2])]
def hulls(P):
    P = np.array(P); zb = .56 * P[:, 2].max(); o = []
    for Q in (P[P[:, 2] <= zb + .06], P[P[:, 2] >= zb]):
        Q = Q[ConvexHull(Q).vertices]; keep = [int(np.argmax(np.linalg.norm(Q - Q.mean(0), axis=1)))]; dist = np.full(len(Q), 1e9)
        while len(keep) < min(36, len(Q)):
            dist = np.minimum(dist, np.linalg.norm(Q - Q[keep[-1]], axis=1)); j = int(np.argmax(dist))
            if dist[j] < .04: break
            keep.append(j)
        o.append(Q[keep])
    return o
HU = {k: hulls(v) for k, v in J['hulls'].items()}
for w in J['crowds']:
    k0 = w['kind']
    for M, e in zip(np.array(w['M']).reshape(-1, 4, 4), w['d']):
        A, t = M[:3, :3].T, M[3, :3]; yaw = math.atan2(A[1, 0], A[0, 0])
        if k0 == 'tree': new('tree_trunk', t, yaw); add(CYL, 'tree_trunk', t + [0, 0, (e['b'] + .45 * (e['h'] - e['b'])) / 2 - .1], (e['tr'], (e['b'] + .45 * (e['h'] - e['b'])) / 2 + .1, 0)); add(ELL, 'tree_crown', t + [0, 0, (e['b'] + e['h']) / 2], (e['r'], e['r'], (e['h'] - e['b']) / 2)); continue
        k = 'car' if k0.startswith('car') else k0; new(k, t, yaw); A = A / np.linalg.norm(A, axis=0)
        if k0[4:] in HU:
            for Q in HU[k0[4:]]: cvx.append((KI['car'], len(obj) - 1, Q @ A.T + t))
            continue
        for s in shapes(k, w, e):
            if s[0] == CAP: seg(k, A @ s[2] + t, A @ s[3] + t, s[4])
            else: add(s[0], k, A @ s[2] + t, s[3], A)
# stairs, hand rails, railings at the water, wires, floats
new('stairs', (0, 0, 0))
for x, y, z0, z1, l, w, r in J['stairs']: c, s = math.cos(r), math.sin(r); add(BOX, 'stairs', (x, y, (z0 + z1) / 2), (l / 2, w / 2, (z1 - z0) / 2), np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]))
new('handrail', (0, 0, 0))
for P in J['stairRails']:
    for i in range(0, 8, 2): seg('handrail', P[i], P[i + 2], .024)
    for p in P: seg('handrail', (p[0], p[1], p[2] - 1.2), p, .02)
for x0, y0, z0, x1, y1, z1 in J['rails']:
    a, b = np.array([x0, y0, z0]), np.array([x1, y1, z1]); l = np.hypot(*(b - a)[:2]); seg('handrail', a + [0, 0, 1.1], b + [0, 0, 1.1], .035); m = max(1, round(l / 2)); u = (b - a) / np.linalg.norm(b - a); n = np.array([-u[1], u[0], 0]) / np.hypot(u[0], u[1])
    for i in range(m): p = a + (b - a) * i / m; add(BOX, 'rail_post', p + [0, 0, .52], (.025, .025, .56), np.c_[u * [1, 1, 0] / np.hypot(u[0], u[1]), n, [0, 0, 1]])
    add(BOX, 'rail_panel', (a + b) / 2 + [0, 0, .57], (np.linalg.norm(b - a) / 2, .01, .41), np.c_[u, n, np.cross(u, n)])
new('wire', (0, 0, 0))
for a, b, sag in J['wires']:
    a, b = np.array(a), np.array(b); n = 6 if sag > .2 else 2; pt = [a + (b - a) * i / n - [0, 0, sag * 4 * i / n * (1 - i / n)] for i in range(n + 1)]
    for p, q in zip(pt, pt[1:]): seg('wire', p, q, .011)
for F in d['floats']:
    F = np.array(F, float)
    if F[:, 0].min() < -390: continue
    new('float', (*F.mean(0), d['water']))
    for Q in convex(F): prism('float', Q, d['water'] - .3, d['water'] + .55)
# kerb stones: 0.5 m wide blocks behind the kerb line, shorter where a ramp lowers them
new('kerb', (0, 0, 0)); nk = 0; RP = np.array([r['p'] for r in d['ramps']])
for K in d['kerbs']:
    K = np.array(K, float); K = np.r_[K, K[:1]] if np.hypot(*(K[0] - K[-1])) < 3 else K; pts = [K[0]]
    for a, b in zip(K, K[1:]):
        l = np.hypot(*(b - a)); m = max(1, math.ceil(l / 2))
        for i in range(m):
            p, q = a + (b - a) * i / m, a + (b - a) * (i + 1) / m; c = max(1, math.ceil(l / m / .4)) if np.hypot(*(RP - (p + q) / 2).T).min() < 3.2 else 1; pts += [p + (q - p) * j / c for j in range(1, c + 1)]
    for a, b in zip(pts, pts[1:]):
        l = np.hypot(*(b - a)); m = (a + b) / 2
        if l < .02 or abs(m[0]) > S.HX - .2 or abs(m[1]) > S.HY - .2 or S.shore_dist(*m) < .3: continue
        u = (b - a) / l; n = np.array([-u[1], u[0]]); n = n if S.kerb_dist(*(m + n * .3)) > S.kerb_dist(*(m - n * .3)) else -n; wd = .5 if S.kerb_dist(*(m + n * .5)) > .2 else .25; z = lambda p: S.ground(*p) + S.kerb_at(*p, max(.0, (p - m) @ n)); za, zb, zi, zo = z(a), z(b), z(m + n * wd), z(m)
        e1 = np.array([*(u * l), zb - za]); e1 /= np.linalg.norm(e1); e2 = np.array([*(n * wd), zi - zo]); e2 -= e1 * (e2 @ e1); e2 /= np.linalg.norm(e2); up = np.cross(e1, e2)
        if up[2] < 0: e1 = -e1; up = -up
        add(BOX, 'kerb', np.array([*(m + n * wd / 2), (zo + zi + (za + zb) / 2 - zo) / 2 + 0 * zi]) - up * .2, (l / 2 + .01, wd / 2, .2), np.c_[e1, e2, up]); nk += 1
# what kind of place is where: 0.5 m raster
KD = S.d['kinds']; plant, deck = S.kinds(1), S.kinds(2); N = int(2 * S.HX / .5); NY = int(2 * S.HY / .5); lab = np.zeros((NY, N), np.uint8); LAB = ['water', 'street', 'sidewalk', 'crossing', 'planting', 'building', 'parking', 'deck', 'steep', 'stairs', 'ramp']; cs = [(np.array(c['a']), np.array(c['b']), c['width']) for c in d['crossings']]; G = lambda x, y: S.ground(x, y)
for j in range(NY):
    for i in range(N):
        x, y = -S.HX + (i + .5) * .5, -S.HY + (j + .5) * .5; a = int((y + S.HY) / S.step), int((x + S.HX) / S.step); k, s, w, lot = S.M[a]
        if s < 128: continue
        if w == 0: lab[j, i] = 5; continue
        if k <= 128: lab[j, i] = 6 if lot > 127 else 1; continue
        gx, gy = G(x + 1, y) - G(x - 1, y), G(x, y + 1) - G(x, y - 1); lab[j, i] = 4 if plant(x, y) > .5 else 8 if gx * gx + gy * gy > .5 else 6 if lot > 127 else 7 if deck(x, y) > .5 else 2
yy, xx = np.mgrid[0:NY, 0:N] * .5 + .25; yy -= S.HY; xx -= S.HX
def fill(a, u, L, W0, W1, v, only):
    p, q = (xx - a[0]) * u[0] + (yy - a[1]) * u[1], -(xx - a[0]) * u[1] + (yy - a[1]) * u[0]; m = (p >= L[0]) & (p <= L[1]) & (q >= W0) & (q <= W1) & np.isin(lab, only); lab[m] = v
for a, b, w in cs: l = np.hypot(*(b - a)); fill(a, (b - a) / l, (-1, l + 1), -w / 2, w / 2, 3, [1])
for r in d['ramps']: fill(r['p'], r['n'], (-.3, r['l']), -r['w'], r['w'], 10, [2, 4])
for x, y, z0, z1, l, w, r in J['stairs']: fill((x, y), (math.cos(r), math.sin(r)), (-l / 2 - .15, l / 2 + .15), -w / 2, w / 2, 9, [2, 4, 8, 7])
# lanes, and the turns between them (right-most lane to right-most, left-most to left-most)
LP = [np.array(l['pts'], float) for l in LN['lanes']]; cum = [np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))] for p in LP]; at = lambda i, s: np.array([np.interp(s, cum[i], LP[i][:, 0]), np.interp(s, cum[i], LP[i][:, 1])]); turns = []; heads = [np.gradient(p, axis=0) for p in LP]; heads = [h / np.maximum(np.hypot(*h.T), 1e-9)[:, None] for h in heads]
def beside(i, s, side):
    q, h = at(i, s), at(i, s + .5) - at(i, s - .5); h /= max(np.hypot(*h), 1e-9); p = q + np.array([h[1], -h[0]]) * side * 3.4
    return any(j != i and (dd := np.hypot(*(LP[j] - p).T)).min() < 1.3 and heads[j][dd.argmin()] @ h > .8 for j in range(len(LP)))
for i in range(len(LP)):
    for j in range(len(LP)):
        if i == j: continue
        D2 = np.hypot(LP[i][:, None, 0] - LP[j][None, :, 0], LP[i][:, None, 1] - LP[j][None, :, 1]); a, b = np.unravel_index(D2.argmin(), D2.shape)
        if D2[a, b] > 1.5 or abs(heads[i][a] @ heads[j][b]) > .5: continue
        side = np.sign(-(heads[i][a][0] * heads[j][b][1] - heads[i][a][1] * heads[j][b][0]))      # +1 right turn, -1 left turn
        r = 7. if side > 0 else 10.; s0, s1 = cum[i][a] - r, cum[j][b] + r
        if s0 < 2 or s1 > cum[j][-1] - 2 or beside(i, s0 - 4, side) or beside(j, s1 + 4, side): continue
        p0, p1, q = at(i, s0), at(j, s1), LP[i][a]; t = np.linspace(0, 1, 13)[:, None]; P = (1 - t) ** 2 * p0 + 2 * t * (1 - t) * q + t * t * p1
        if abs(P).max() < S.HX and max(S.kerb_dist(*p) for p in P) > -1.: continue
        turns.append((i, s0, j, s1, side, P))
Pm = np.array([p[3:] for p in prim], np.float32); cv = [c[2] for c in cvx]; ob = np.array([o[1:] for o in obj], np.float32); st = [(i, s, p) for i, l in enumerate(LN['lanes']) for s, p in l['stops']]
meta = dict(name='seattle_v1', geometry='v1', about='Solid world of the scene "Seattle waterfront". Metres; x uphill, y along the shore, z up (NAVD88). An approximation: not for navigation, surveying or safety use.', licence='Derived from OpenStreetMap, (c) OpenStreetMap contributors, https://www.openstreetmap.org/copyright. This file is available under the Open Database License 1.0, https://opendatacommons.org/licenses/odbl/1-0/. Heights: U.S. Geological Survey, 3DEP (public domain).', origin=d['origin'], half=d['half'], water=d['water'], kerb=d['kerb'], kinds=KIND, labels=LAB, prim_types=['box', 'cylinder', 'capsule', 'ellipsoid'], unseen=['rail_panel'], signal=dict(cycle=LN['signal']['cycle'], green=LN['signal']['green'], yellow=LN['signal']['yellow'], phase_start=[0, LN['signal']['cycle'] / 2]), mask_step=S.step, label_step=.5, lane_street=[l['street'] for l in LN['lanes']])
W = d['wide']['height']; import base64, zlib
WM = d['wide']['masks']; land = raster(WM, 'u1')[..., 1]; FG = raster(W, '<u2')[..., 0] * W['scale'] + W['offset']; q = np.clip((np.arange(W['w']) / (W['w'] - 1) * WM['w']).astype(int), 0, WM['w'] - 1); FG = np.where(land[np.ix_(q, q)] < 120, d['water'] - 5.3, FG)
if TILE: meta.update(name='seattle_large_' + TILE, geometry='v2', offset=OFF)
out = os.path.join(ROOT, 'data', f'seattle_large_{TILE}.solid.npz' if TILE else 'seattle_v1.solid.npz')
if not TILE and os.path.exists(os.path.join(ROOT, 'data', 'seattle_v1.frozen.json')): out = os.path.join(ROOT, 'data', 'raw', 'candidate.solid.npz'); print('geometry v1 is frozen: writing a candidate, compare it with tools/freeze.py check')
np.savez_compressed(out, meta=np.array(json.dumps(meta)), ground=np.round(S.H * 100).astype(np.int16), kerb_dist=S.M[..., 0], shore_dist=S.M[..., 1], label=lab, far_ground=np.round(FG * 100).astype(np.int16),
    ramps=np.array([[*r['p'], *r['n'], r['w'], r['l'], r['f']] for r in d['ramps']], np.float32), prim_type=np.array([p[0] for p in prim], np.uint8), prim_kind=np.array([p[1] for p in prim], np.uint8), prim_obj=np.array([p[2] for p in prim], np.int32), prim_pos=Pm[:, :3], prim_quat=Pm[:, 3:7], prim_size=Pm[:, 7:10],
    cvx_kind=np.array([c[0] for c in cvx], np.uint8), cvx_obj=np.array([c[1] for c in cvx], np.int32), cvx_start=np.r_[0, np.cumsum([len(c) for c in cv])].astype(np.int32), cvx_vert=np.vstack(cv).astype(np.float32), obj_kind=np.array([o[0] for o in obj], np.uint8), obj_pos=ob[:, :3], obj_yaw=ob[:, 3],
    lane_start=np.r_[0, np.cumsum([len(p) for p in LP])].astype(np.int32), lane_xy=np.vstack(LP or [np.zeros((0, 2))]).astype(np.float32), stop_lane=np.array([s[0] for s in st], np.int32), stop_s=np.array([s[1] for s in st], np.float32), stop_phase=np.array([s[2] for s in st], np.uint8), stop_lines=np.array([[*s['a'], *s['b']] for s in d['stop_lines']], np.float32), crossings=np.array([[*c['a'], *c['b'], c['width']] for c in d['crossings']], np.float32),
    turn=np.array([[t[0], t[2], t[4]] for t in turns], np.int32), turn_s=np.array([[t[1], t[3]] for t in turns], np.float32), turn_xy=np.array([t[5] for t in turns], np.float32), signal_pos=np.array([[M[12], M[13], M[14], math.atan2(M[1], M[0]), e['phase']] for w in J['crowds'] if w['kind'] == 'signal' for M, e in zip(np.array(w['M']).reshape(-1, 16), w['d'])], np.float32))
from collections import Counter
print('file MB', round(os.path.getsize(out) / 1e6, 2), 'primitives', len(prim), 'convex pieces', len(cvx), 'objects', len(obj), 'kerb stones', nk, 'house parts kept', kept, 'of', len(J['boxes']), 'lanes', len(LP), 'turns', len(turns)); print(Counter(KIND[p[1]] for p in prim)); print(Counter(KIND[c[0]] for c in cvx)); print({LAB[k]: int(v) // 4 for k, v in zip(*np.unique(lab, return_counts=True))}, 'm2')
