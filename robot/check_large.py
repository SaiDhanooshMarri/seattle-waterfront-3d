"""Checks of the larger area:  python robot/check_large.py
1. inside the first square every answer and every solid is exactly that of version 1   2. no step in the ground where two parts meet   3. each part can be built in MuJoCo and boxes come to rest on it"""
import numpy as np
from city import City
from large import LargeCity
rng = np.random.default_rng(3); v1, L = City(), LargeCity(); bad = []
x, y = rng.uniform(-300, 300, 200000), rng.uniform(-300, 300, 200000)
for k in ('ground', 'surface', 'kerb_dist', 'shore_dist', 'label'):
    if not np.array_equal(getattr(v1, k)(x, y), getattr(L, k)(x, y)): bad.append('v1 answers differ: ' + k)
print('first square, 200,000 points, five questions:', 'same' if not bad else bad)
P, C = L.solids(); a = v1.a; far = v1.kinds.index('far_building'); k = a['prim_kind'] != far; n = int(k.sum()); own = P['kind'][:len(P['kind'])] != far
same = all(np.array_equal(a[f'prim_{q}'][k], P[q][:(m := len(a['prim_kind']))][P['kind'][:m] != far][:n]) for q in ('type', 'kind', 'quat', 'size')) and np.allclose(a['prim_pos'][k], P['pos'][:len(k)][P['kind'][:len(k)] != far][:n], atol=1e-6)
print('solids of version 1:', n, 'same' if same else 'DIFFERENT', '; all parts:', len(P['kind']), 'simple and', len(C), 'convex solids'); same or bad.append('v1 solids differ')
lines = [((-300, 300), (300, 300)), ((-300, -300), (300, -300)), ((300, -900), (300, 900)), ((300, 300), (600, 300)), ((300, -300), (600, -300))]
for p, q in lines:
    t = np.linspace(.001, .999, 6000)[:, None]; m = np.array(p) * (1 - t) + np.array(q) * t; d = np.array([0, .02]) if p[1] == q[1] else np.array([.02, 0]); g = np.abs(L.ground(*(m + d).T) - L.ground(*(m - d).T)); s = np.abs(L.surface(*(m + d).T) - L.surface(*(m - d).T)); print(f'border {p} to {q}: step of the ground mean {g.mean() * 100:.1f} cm, 99 % {np.quantile(g, .99) * 100:.1f}, highest {g.max() * 100:.0f} cm at {m[g.argmax()].round().tolist()}; with kerbs over 5 cm: {(s > .05).mean() * 100:.1f} %')
    if np.quantile(g, .99) > .1: bad.append(f'step at the border {p} {q}')
import mujoco as mj
for (c, o), name in zip(L.parts, ('v1', 'n', 's', 'ne', 'e', 'se')):
    pts = np.array(c.random_points(rng, 60, ('sidewalk', 'street')))[:, :2]; pts = pts[(np.abs(pts) < np.array(c.half) - 35).all(1)][:1]; X, Y = pts[0]; sp = c.mujoco(area=(X - 30, Y - 30, X + 30, Y + 30)); free = c.random_points(rng, 40000, ('sidewalk', 'street')); Q = [tuple(q) for q in free[(np.abs(free - [X, Y]) < 26).all(1)][:25]]
    for i, (u, v) in enumerate(Q): b = sp.worldbody.add_body(name=f'box{i}', pos=[u, v, float(c.surface(u, v)) + 1.]); b.add_freejoint(); b.add_geom(type=mj.mjtGeom.mjGEOM_BOX, size=[.15] * 3, density=300)
    M = sp.compile(); D = mj.MjData(M); [mj.mj_step(M, D) for _ in range(int(5 / M.opt.timestep))]; ids = [M.body(f'box{i}').id for i in range(len(Q))]; z = D.xpos[ids]; low = z[:, 2] - c.surface(z[:, 0], z[:, 1]); fell = int((low < .05).sum()); print(f'{name}: {len(Q)} boxes near {X:.0f}, {Y:.0f}: through the ground {fell}, height of the centre over the ground {low.min():.2f} to {low.max():.2f} m'); fell and bad.append(f'boxes fell through in {name}')
print('large check passed' if not bad else 'large check FAILED: ' + '; '.join(bad)); raise SystemExit(bool(bad))
