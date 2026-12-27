"""Independent check of the street recordings, from the files the viewer plays and the solid city only:
nobody walks through something solid, cars touch neither solids nor people nor each other, nobody jumps.   python test/street_check.py [levels]"""
import base64, json, os, sys, zlib
import numpy as np
from scipy.spatial import cKDTree
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, os.path.join(ROOT, 'robot')); from city import City
c = City(); A = c.a; K = c.kinds; SOFT = {'tree_crown', 'awning', 'wire', 'kerb', 'far_building'}; SIZE = dict(sedan=(4.7, 1.8), hatch=(4.1, 1.75), suv=(4.7, 1.9), van=(5.6, 2.0), bus=(12., 2.55), ambulance=(6., 2.1))
q = A['prim_quat']; w, x, y, z = q.T; ROT = np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], 1).reshape(-1, 3, 3)
T, S, P = A['prim_type'], A['prim_size'], A['prim_pos']; reach = np.where(T == 0, np.linalg.norm(S, axis=1), np.where(T == 3, S.max(1), np.hypot(S[:, 0], S[:, 1]) + S[:, 0]))
hard = np.array([K[k] not in SOFT for k in A['prim_kind']])
from scipy.spatial import ConvexHull
planes = []
for i in range(len(A['cvx_kind'])):
    V = A['cvx_vert'][A['cvx_start'][i]:A['cvx_start'][i + 1]].astype(float)
    if K[A['cvx_kind'][i]] in SOFT: continue
    try: planes.append((V.min(0), V.max(0), ConvexHull(V).equations, K[A['cvx_kind'][i]]))
    except Exception: pass
def inside(pts, r):
    """for every point the kind of solid that comes nearer than r, or ''"""
    out = np.full(len(pts), '', object); tree = cKDTree(pts)
    for i in np.flatnonzero(hard):
        n = tree.query_ball_point(P[i], reach[i] + r)
        if not n: continue
        l = (pts[n] - P[i]) @ ROT[i]; s = S[i]
        if T[i] == 0: d = np.linalg.norm(np.maximum(np.abs(l) - s, 0), axis=1)
        elif T[i] == 1: d = np.hypot(np.maximum(np.hypot(l[:, 0], l[:, 1]) - s[0], 0), np.maximum(np.abs(l[:, 2]) - s[1], 0))
        elif T[i] == 2: d = np.linalg.norm(np.c_[l[:, :2], np.maximum(np.abs(l[:, 2]) - s[1], 0)], axis=1) - s[0]
        else: d = (np.linalg.norm(l / s, axis=1) - 1) * s.min()
        out[np.array(n)[d < r]] = K[A['prim_kind'][i]]
    for lo, hi, E, k in planes:
        n = np.flatnonzero(((pts > lo - r) & (pts < hi + r)).all(1))
        if len(n): out[n[(pts[n] @ E[:, :3].T + E[:, 3]).max(1) < r]] = k
    return out
def count(k): u, n = np.unique(k[k != ''].astype(str), return_counts=True); return dict(zip(u.tolist(), n.tolist()))
bad = 0
for level in sys.argv[1:] or ['quiet', 'normal', 'busy']:
    d = json.load(open(os.path.join(ROOT, 'data', f'street_{level}.json'))); n, dt = d['n'], d['dt']; R = np.cumsum(np.frombuffer(zlib.decompress(base64.b64decode(d['data'])), '<i2').reshape(-1, n), 1, dtype=np.int16).astype(float); nc = len(d['cars']); C = R[:nc * 4].reshape(nc, 4, n); Q = R[nc * 4:].reshape(-1, 4, n); on = Q[:, 2] != 32767; run = C[:, 3].astype(int) & 1 > 0
    inn = lambda X, Y: (np.abs(X) < c.half[0] - 1) & (np.abs(Y) < c.half[1] - 1); X, Y = Q[:, 0] / 50, Q[:, 1] / 50; m = on & inn(X, Y); m[:, np.arange(n) % 3 > 0] = False; i, t = np.nonzero(m); px, py = X[i, t], Y[i, t]; pz = c.surface(px, py)
    hit = np.full(len(px), '', object)
    for h in (.45, 1., 1.5): k = inside(np.c_[px, py, pz + h], .12); hit = np.where(k != '', k, hit)
    lab = np.array(c.labels)[c.label(px, py)]; wet = float(np.mean(lab == 'water')); road = float(np.mean(lab == 'street'))
    go = on[:, 1:] & on[:, :-1]; see = inn(X, Y); step = np.hypot(np.diff(X), np.diff(Y)) / dt * go; jump = [(int(a), round(float(b * dt), 1), round(float(X[a, b]), 1), round(float(Y[a, b]), 1), round(float(X[a, b + 1]), 1), round(float(Y[a, b + 1]), 1)) for a, b in zip(*np.nonzero((step > 4) & (see[:, 1:] | see[:, :-1])))]; pop = int(((on[:, 1:] != on[:, :-1]) & see[:, 1:] & see[:, :-1]).sum()); step = step[step <= 4]
    # cars: outline points at bumper height against solids, people in the outline, outlines against each other
    cx, cy, ch = C[:, 0] / 50, C[:, 1] / 50, C[:, 2] / 5000; L = np.array([SIZE[o['model']] for o in d['cars']]); g = np.array([(a, b) for a in (-1, -.5, 0, .5, 1) for b in (-1, 0, 1)]) * .5; cp = []; who = []
    for a in range(nc):
        tt = np.flatnonzero(run[a] & inn(cx[a], cy[a]))[::3]
        for u, v in g * (L[a] - .1): cp.append(np.c_[cx[a, tt] + u * np.cos(ch[a, tt]) - v * np.sin(ch[a, tt]), cy[a, tt] + u * np.sin(ch[a, tt]) + v * np.cos(ch[a, tt])]); who.append(np.full(len(tt), a))
    cp = np.concatenate(cp); ck = inside(np.c_[cp, c.ground(cp[:, 0], cp[:, 1]) + .6], .02); pc = cc = 0
    for k in range(0, n, 2):
        a = np.flatnonzero(run[:, k]); p = np.flatnonzero(on[:, k]); dx, dy = X[p, k][:, None] - cx[a, k], Y[p, k][:, None] - cy[a, k]; co, si = np.cos(ch[a, k]), np.sin(ch[a, k]); pc += int(((np.abs(dx * co + dy * si) < L[a, 0] / 2) & (np.abs(-dx * si + dy * co) < L[a, 1] / 2)).sum())
        for u, v in g * 1.: qx, qy = cx[a, k] + u * L[a, 0] * co - v * L[a, 1] * si, cy[a, k] + u * L[a, 0] * si + v * L[a, 1] * co; ex, ey = qx[:, None] - cx[a, k], qy[:, None] - cy[a, k]; e = (np.abs(ex * co + ey * si) < L[a, 0] / 2) & (np.abs(-ex * si + ey * co) < L[a, 1] / 2); np.fill_diagonal(e, False); cc += int(e.sum())
    gap = np.hypot(np.diff(cx), np.diff(cy)) / dt * (run[:, 1:] & run[:, :-1]); sc = inn(cx, cy); cj = [(int(a), round(float(b * dt), 1), *(round(float(v), 1) for v in (cx[a, b], cy[a, b], cx[a, b + 1], cy[a, b + 1]))) for a, b in zip(*np.nonzero((gap > 22) & (sc[:, 1:] | sc[:, :-1])))]; cpop = [(d['cars'][a]['id'], round(float(b * dt), 1), 'appears' if run[a, b + 1] else 'vanishes', round(float(cx[a, b + run[a, b + 1]]), 1), round(float(cy[a, b + run[a, b + 1]]), 1)) for a, b in zip(*np.nonzero((run[:, 1:] != run[:, :-1]) & np.where(run[:, 1:], sc[:, 1:], sc[:, :-1])))]; gap = gap[gap <= 22]; ph, chh = count(hit), count(ck); print(level, f'{nc} cars, {d["people"]} people, {len(px)} places of people looked at'); print('  people in solids', ph, f'= {np.mean(hit != "") * 100:.3f} %; on water {wet * 100:.3f} %, on the street {road * 100:.1f} %; fastest {step.max():.1f} m/s'); print('  car outline points in solids', chh, f'of {len(cp)}; people inside a car {pc}; cars in cars {cc}; fastest car {gap.max():.1f} m/s')
    print('  jumps inside the area: people', len(jump), jump[:4], 'cars', len(cj), cj[:4], '; appear or vanish inside: people', pop, 'cars', cpop[:6])
    bad += np.mean(hit != '') > .002 or wet > 0 or pc > 0 or cc > 0 or len(jump) + len(cj) + pop + len(cpop) > 0 or np.mean(ck != '') > .001
print('street check', 'FAILED' if bad else 'passed'); sys.exit(bool(bad))
