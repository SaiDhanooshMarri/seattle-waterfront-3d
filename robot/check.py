"""Checks of the solid city: python robot/check.py [drop] [camera] [speed]
drop    20 boxes fall on streets, pavements, ramps, decks, stairs, roofs and cars and must come to rest on what is there
camera  distances in ten pictures of the viewer (data/raw/ranges.bin, from tools/export_solid.mjs) against rays in MuJoCo from the same places
speed   time per step and memory for a small and a large part of the city"""
import json, os, sys, time
import numpy as np
import mujoco as mj
from city import City
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

def drop(c):
    rng = np.random.default_rng(4); places = [(k, *p) for k, n in (('street', 4), ('sidewalk', 4), ('ramp', 3), ('crossing', 2), ('deck', 2), ('stairs', 1)) for p in c.random_points(rng, n, (k,), 20)]
    A = c.a; ok = A['obj_kind'] == c.kinds.index('car'); places += [('car', *A['obj_pos'][i][:2]) for i in rng.choice(np.nonzero(ok)[0], 2)]; ok = (A['obj_kind'] == c.kinds.index('building')) & (np.abs(A['obj_pos'][:, :2]).max(1) < 250); places += [('roof', *A['obj_pos'][i][:2]) for i in rng.choice(np.nonzero(ok)[0], 2)]; bad = 0; H = np.array([.2, .15, .08])
    for k, x, y in places:
        s = c.mujoco(area=(x - 12, y - 12, x + 12, y + 12), crowns=None, far=0); m = s.compile(); d = mj.MjData(m); mj.mj_forward(m, d); g = np.zeros(1, np.int32); top = 400. - mj.mj_ray(m, d, np.array([x, y, 400.]), np.array([0, 0, -1.]), np.array([0, 1, 0, 0, 0, 0], np.uint8), 1, -1, g, None)
        b = s.worldbody.add_body(name='box', pos=[x, y, top + .6]); b.add_freejoint(); b.add_geom(type=mj.mjtGeom.mjGEOM_BOX, size=H, mass=3, friction=[1, .005, .0001], group=5); s.option.timestep = .002; m = s.compile(); d = mj.MjData(m)
        for _ in range(2000): mj.mj_step(m, d)
        R = d.xmat[1].reshape(3, 3); P = d.xpos[1] + (np.array([[a, e, -1] for a in (-1, 1) for e in (-1, 1)]) * H) @ R.T; speed = float(np.abs(d.qvel).max()); under = [p[2] + .3 - mj.mj_ray(m, d, p + [0, 0, .3], np.array([0, 0, -1.]), np.array([0, 1, 0, 0, 0, 0], np.uint8), 1, -1, g, None) for p in P]; gap = P[:, 2] - under; err = abs(float(np.min(gap))); down = float(top - d.xpos[1][2]); good = err < .015 and speed < .05 and down < 1.5; bad += not good
        want = float(c.surface(*d.xpos[1][:2])); on = f'{d.xpos[1][2] - H[2] - want:+.3f}' if k in ('street', 'sidewalk', 'ramp', 'crossing', 'deck') else '     -'
        print(f'{k:9s} ({x:7.1f},{y:7.1f})  lowest corner {np.min(gap) * 1000:+6.1f} mm  middle above surface() {on} m  speed {speed:.3f}  {"ok" if good else "LOOK"}')
    print('drop tests', len(places), 'not good', bad)

def camera(c):
    raw = os.path.join(ROOT, 'data', 'raw'); J = json.load(open(os.path.join(raw, 'ranges.json'))); w, h = J['w'], J['h']; A = np.fromfile(os.path.join(raw, 'ranges.bin'), np.float32).reshape(-1, h, w); s = c.mujoco(grid=.5, crowns=None, far=900); m = s.compile(); d = mj.MjData(m)
    for g in range(m.ngeom):
        if m.geom(g).name.startswith('wire'): m.geom_group[g] = 4
    mj.mj_forward(m, d); grp = np.array([0, 1, 0, 0, 0, 0], np.uint8); step = 2; t0 = time.time(); every = []
    for n, (p, t) in enumerate(J['cams']):
        p, t = np.array(p, float), np.array(t, float); f = t - p; f /= np.linalg.norm(f); r = np.cross(f, [0, 0, 1]); r /= np.linalg.norm(r); u = np.cross(r, f); k = np.tan(np.radians(J['fov'] / 2)); jj, ii = np.mgrid[step // 2:h:step, step // 2:w:step]; V = f + ((ii + .5) / w * 2 - 1)[..., None] * k * w / h * r + ((jj + .5) / h * 2 - 1)[..., None] * k * u; V = V.reshape(-1, 3); V /= np.linalg.norm(V, axis=1)[:, None]
        ids, D = np.full(len(V), -1, np.int32), np.zeros(len(V)); mj.mj_multiRay(m, d, p, V.ravel(), grp, 1, -1, ids, D, None, len(V), 900.); P = p + V * D[:, None]; D = np.where((ids < 0) | (P[:, 2] < c.water - .1), 0, D); a = A[n][jj, ii].ravel(); a = np.where((a > 850) | (p[2] + V[:, 2] * a < c.water - .1), 0, a); both = (a > 0) & (D > 0); e = (D - a)[both]; q = np.abs(e); T = c.a['prim_kind'] == c.kinds.index('tree_crown'); cp, cs = c.a['prim_pos'][T], c.a['prim_size'][T]; W = p + V * a[:, None]; leaf = (np.array([((np.abs(W - o) / (z * 1.12)) ** 2).sum(1) < 1 for o, z in zip(cp, cs)]).any(0) & (a > 0)); lim = np.maximum(.25, .01 * a[both]); one = ((a > 0) != (D > 0)) & ~leaf; good = q <= lim; good |= leaf[both]; far = np.nonzero(both)[0][~good]; kinds = {}
        for i in far: g = ids[i]; nm = c.kind_of(m, g); kinds[nm] = kinds.get(nm, 0) + 1
        every.append(good.mean()); print(f'picture {n}: rays {len(V)}  median difference {np.median(q) * 100:.1f} cm  within 25 cm or 1 % {100 * good.mean():.1f} %  (branches in a crown {100 * leaf.mean():.1f} %)  hit in only one {100 * one.mean():.1f} %  differing rays end on', dict(sorted(kinds.items(), key=lambda z: -z[1])[:4]))
        if '-v' in sys.argv:
            o = np.nonzero(one)[0]
            for i in o[np.random.default_rng(0).choice(len(o), min(6, len(o)), False)]: print('    one:', c.kind_of(m, ids[i]) if ids[i] >= 0 else '-', 'viewer', (p + V[i] * a[i]).round(1) if a[i] else '-', 'solid', (p + V[i] * D[i]).round(1) if D[i] else '-')
            for i in far[np.random.default_rng(0).choice(len(far), min(8, len(far)), False)]: print('   ', c.kind_of(m, ids[i]), 'viewer', (p + V[i] * a[i]).round(1), 'solid', (p + V[i] * D[i]).round(1))
    print('mean', round(100 * float(np.mean(every)), 1), '%  time', round(time.time() - t0, 1), 's')

def speed(c):
    for name, kw in (('120 x 140 m, 0.25 m ground', dict(area=(-60, -140, 60, 0))), ('whole city, 0.5 m ground, without small things', dict(grid=.5, small=False)), ('whole city, 0.25 m ground', dict())):
        t = time.time(); s = c.mujoco(**kw)
        for i in range(4):
            b = s.worldbody.add_body(pos=[-5 + 3 * i, -96, float(c.surface(-5 + 3 * i, -96)) + .5]); b.add_freejoint(); b.add_geom(type=mj.mjtGeom.mjGEOM_BOX, size=[.4, .3, .1], mass=20)
            for a, e in ((-1, -1), (-1, 1), (1, -1), (1, 1)): q = b.add_body(pos=[.3 * a, .35 * e, -.1]); q.add_joint(axis=[0, 1, 0], damping=.01); q.add_geom(type=mj.mjtGeom.mjGEOM_CYLINDER, size=[.12, .04, 0], quat=[.7071, .7071, 0, 0], mass=1)
        m = s.compile(); d = mj.MjData(m); t1 = time.time(); mj.mj_step(m, d, 1000); t2 = time.time(); print(f'{name}: ready in {t1 - t:.1f} s, {m.ngeom} geoms, model {mj.mj_sizeModel(m) / 1e6:.0f} MB, 4 wheeled robots {(t2 - t1):.3f} ms per step, contacts {d.ncon}')

if __name__ == '__main__':
    c = City(); what = [a for a in sys.argv[1:] if a[0] != '-'] or ['drop', 'camera', 'speed']
    for k in what: dict(drop=drop, camera=camera, speed=speed)[k](c)
