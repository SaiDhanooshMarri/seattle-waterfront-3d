"""Loads the solid city (geometry v1). Needs only numpy; MuJoCo is imported when a model is built.

    from city import City
    c = City()
    z = c.surface(12.0, -40.0)                  # height of street or pavement
    spec = c.mujoco(area=(-60, -140, 60, 0))    # mujoco.MjSpec with the city, add your robot and compile
"""
import json, math, os
import numpy as np
FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'data', 'seattle_v1.solid.npz')
PARK = os.path.join(os.path.dirname(FILE), 'park_v1.solid.npz')
COLOUR = dict(building=(.62, .56, .50), far_building=(.55, .55, .56), parapet=(.50, .46, .42), building_part=(.45, .43, .42), awning=(.25, .35, .45), kerb=(.62, .60, .56), tree_trunk=(.32, .24, .17), tree_crown=(.45, .50, .20, .75), car=(.30, .36, .46), wire=(.05, .05, .05), pile=(.30, .24, .18), float=(.45, .38, .28), hydrant=(.65, .10, .05), rail_panel=(.5, .5, .5, .15), stairs=(.58, .55, .50), boat=(.80, .80, .78))
SMALL = ('wire', 'rail_post', 'bike', 'bikerack', 'meter', 'sign', 'board', 'parcels', 'crates', 'building_part')

class City:
    def __init__(self, path=FILE, park=False):
        """park=True adds the optional layer park_v1 (planted park, pier with playground, observation wheel); the default is geometry v1 alone"""
        with np.load(path) as f: self.a = {k: f[k] for k in f.files}
        self.meta = json.loads(str(self.a.pop('meta')))
        if park: self._add_layer(PARK)
        m = self.meta; self.kinds, self.labels = m['kinds'], m['labels']; self.half, self.water, self.kerb = m['half'], m['water'], m['kerb']; self.z = self.a['ground'].astype(np.float32) * .01
        a = math.radians(m['origin']['angle_deg']); self._c, self._s = math.cos(a), math.sin(a); s = self.a['lane_start']; self.lanes = [self.a['lane_xy'][s[i]:s[i + 1]] for i in range(len(s) - 1)]

    def _add_layer(self, path):
        with np.load(path) as f: b = {k: f[k] for k in f.files}
        names = json.loads(str(b['meta']))['kinds']; have = self.meta['kinds']; have += [k for k in names if k not in have]; b['prim_kind'] = np.array([have.index(k) for k in names])[b['prim_kind']]; b['prim_obj'] = b['prim_obj'] + 100000
        for k in ('prim_type', 'prim_kind', 'prim_obj', 'prim_pos', 'prim_quat', 'prim_size'): self.a[k] = np.concatenate([self.a[k], b[k].astype(self.a[k].dtype)])

    # ---- ground (all functions take numbers or arrays)
    def ground(self, x, y):
        """height without the kerb step: two flat triangles per square metre, the same as in the viewer"""
        z = self.z; u = np.clip(np.asarray(x, float) + self.half[0], 0, z.shape[1] - 1.001); v = np.clip(np.asarray(y, float) + self.half[1], 0, z.shape[0] - 1.001); i, j = u.astype(int), v.astype(int); p, q = u - i, v - j; a, b, c, d = z[j, i], z[j, i + 1], z[j + 1, i], z[j + 1, i + 1]
        return np.where(p > q, a + (b - a) * p + (d - b) * q, a + (d - c) * p + (c - a) * q)
    def _mask(self, k, x, y):
        D = self.a[k]; s = self.meta['mask_step']; u = np.clip((np.asarray(x, float) + self.half[0]) / s - .5, 0, D.shape[1] - 1.001); v = np.clip((np.asarray(y, float) + self.half[1]) / s - .5, 0, D.shape[0] - 1.001); i, j = u.astype(int), v.astype(int); p, q = u - i, v - j
        return ((D[j, i] * (1 - p) + D[j, i + 1] * p) * (1 - q) + (D[j + 1, i] * (1 - p) + D[j + 1, i + 1] * p) * q - 128) * 6 / 127
    def kerb_dist(self, x, y):
        """metres to the kerb line, up to 6; above 0 on the pavement, below 0 on the street"""
        return self._mask('kerb_dist', x, y)
    def shore_dist(self, x, y):
        """metres to the edge of the water, up to 6; above 0 on land"""
        return self._mask('shore_dist', x, y)
    def kerb_height(self, x, y):
        """height of the pavement above the street: 0.15 m, less on the dropped kerbs at the crossings"""
        x, y = np.broadcast_arrays(np.asarray(x, float), np.asarray(y, float)); k = self.kerb_dist(x, y); f = np.ones(x.shape); R = self.a['ramps']
        for px, py, nx, ny, w, l, fl in R[(R[:, 0] > x.min() - 4) & (R[:, 0] < x.max() + 4) & (R[:, 1] > y.min() - 4) & (R[:, 1] < y.max() + 4)] if x.size else []:
            dx, dy = x - px, y - py; al = np.abs(dy * nx - dx * ny); m = (np.abs(dx * nx + dy * ny) < 3) & (al < w + fl); f = np.where(m, np.minimum(f, np.maximum(.06, np.maximum(k / l, (al - w) / fl))), f)
        return self.kerb * f
    def surface(self, x, y):
        """height of what one stands on: street, pavement or ramp (no stairs, no roofs)"""
        return self.ground(x, y) + np.where(self.kerb_dist(x, y) > 0, self.kerb_height(x, y), 0)
    def label(self, x, y):
        """index into self.labels: water, street, sidewalk, crossing, planting, building, parking, deck, steep, stairs, ramp"""
        L = self.a['label']; s = self.meta['label_step']; j = np.floor((np.asarray(y, float) + self.half[1]) / s).astype(int); i = np.floor((np.asarray(x, float) + self.half[0]) / s).astype(int); ok = (i >= 0) & (j >= 0) & (i < L.shape[1]) & (j < L.shape[0]); return np.where(ok, L[np.clip(j, 0, L.shape[0] - 1), np.clip(i, 0, L.shape[1] - 1)], 0)
    def walkable(self, x, y, stairs=False): return np.isin(self.label(x, y), [self.labels.index(k) for k in ('sidewalk', 'crossing', 'deck', 'ramp') + (('stairs',) if stairs else ())])
    def random_points(self, rng, n, labels=('sidewalk',), margin=8.):
        """n random places (x, y) with one of these labels"""
        ok = np.isin(self.a['label'], [self.labels.index(k) for k in labels]); b = int(margin / self.meta['label_step']); ok[:b] = ok[-b:] = False; ok[:, :b] = ok[:, -b:] = False; j, i = np.nonzero(ok); k = rng.integers(len(i), size=n); return np.c_[i[k], j[k]] * self.meta['label_step'] - self.half + rng.uniform(0, self.meta['label_step'], (n, 2))

    # ---- traffic
    def signal(self, phase, t):
        """'green', 'yellow' or 'red' for signal phase 0 or 1 at time t in seconds"""
        s = self.meta['signal']; u = (t - s['phase_start'][int(phase)]) % s['cycle']; return 'green' if u < s['green'] else 'yellow' if u < s['green'] + s['yellow'] else 'red'
    def stops(self, lane):
        """[(distance along the lane of the stop line for the front bumper, signal phase)]"""
        m = self.a['stop_lane'] == lane; return list(zip(self.a['stop_s'][m].tolist(), self.a['stop_phase'][m].tolist()))
    def nearest_lane(self, x, y):
        """(lane, distance along it, offset to the left of its centre line)"""
        best = (1e9, 0, 0., 0.)
        for k, P in enumerate(self.lanes):
            a, d = P[:-1], np.diff(P, axis=0); l = np.maximum(np.hypot(*d.T), 1e-9); r = np.array([x, y]) - a; t = np.clip((r * d).sum(1) / l ** 2, 0, 1); e = r - d * t[:, None]; q = np.hypot(*e.T); i = int(q.argmin())
            if q[i] < best[0]: best = (q[i], k, float(l[:i].sum() + t[i] * l[i]), float(q[i] * np.sign(d[i, 0] * r[i, 1] - d[i, 1] * r[i, 0])))
        return best[1:]
    def turns(self, lane):
        """ways to turn off a lane: dicts with the next lane, side (1 right, -1 left), where to leave and join (metres), and the curve"""
        return [dict(lane=int(t[1]), side=int(t[2]), leave=float(s[0]), join=float(s[1]), xy=p) for t, s, p in zip(self.a['turn'], self.a['turn_s'], self.a['turn_xy']) if t[0] == lane]
    def latlon(self, x, y):
        """rough position on the globe (flat-earth formula, good to about a metre in this area)"""
        o = self.meta['origin']; e, n = np.asarray(x) * self._c - np.asarray(y) * self._s, np.asarray(x) * self._s + np.asarray(y) * self._c; return o['lat'] + n / 111320, o['lon'] + e / (111320 * math.cos(math.radians(o['lat'])))

    # ---- physics
    def mujoco(self, area=None, grid=.25, crowns=True, far=60., small=True, spec=None):
        """Adds the city to a mujoco.MjSpec (a new one if none is given) and returns it.
        area    (x0, y0, x1, y1): only this part; None = everything. Smaller areas build and run faster.
        grid    spacing of the ground in metres. 0.25 gives a sharp vertical kerb; above that the street side of a kerb becomes a slope (fine for drones)
        crowns  tree crowns are solid (True), only visible (False) or left out (None)
        far     houses outside the detailed square up to this distance; 0 = none
        small   False leaves out wires, bicycles, meters, signs, railing posts, parcels and small parts of houses"""
        import mujoco as mj
        s = spec or mj.MjSpec(); w = s.worldbody; A = self.a; H, HY = self.half[0], self.half[1]; x0, y0, x1, y1 = area or (-H, -HY, H, HY); x0, y0, x1, y1 = max(x0, -H), max(y0, -HY), min(x1, H), min(y1, HY); kind = self.kinds; T = [mj.mjtGeom.mjGEOM_BOX, mj.mjtGeom.mjGEOM_CYLINDER, mj.mjtGeom.mjGEOM_CAPSULE, mj.mjtGeom.mjGEOM_ELLIPSOID]
        nx, ny = int(round((x1 - x0) / grid)) + 1, int(round((y1 - y0) / grid)) + 1; X, Y = np.meshgrid(np.linspace(x0, x1, nx), np.linspace(y0, y1, ny)); k = self.kerb_dist(X, Y); z = self.ground(X, Y); up = k > (grid if grid <= .25 else 0); z = np.where(up, z + self._kerb_grid(X, Y, k), z); z = np.where(self.shore_dist(X, Y) < 0, self.water - 5.3, z); lo, hi = float(z.min()), float(z.max())
        s.add_hfield(name='city_ground', nrow=ny, ncol=nx, size=[(x1 - x0) / 2, (y1 - y0) / 2, max(hi - lo, .01), 2.], userdata=((z - lo) / max(hi - lo, .01)).astype(np.float32).ravel()); w.add_geom(name='city_ground', type=mj.mjtGeom.mjGEOM_HFIELD, hfieldname='city_ground', pos=[(x0 + x1) / 2, (y0 + y1) / 2, lo], rgba=[.42, .42, .42, 1], group=1)
        w.add_geom(name='city_water', type=mj.mjtGeom.mjGEOM_PLANE, size=[1500, 1500, 10], pos=[0, 0, self.water], rgba=[.10, .22, .28, .8], contype=0, conaffinity=0, group=2)
        if area is None and far:
            F = A['far_ground'] * .01; n = F.shape[0]; h = (n - 1) * 5.; g = np.linspace(-h, h, n); m = (np.abs(g)[None] < H) & (np.abs(g)[:, None] < HY); F = np.where(m, F.min() - 1, F); a, b = float(F.min()), float(F.max()); s.add_hfield(name='far_ground', nrow=n, ncol=n, size=[h, h, b - a, 2.], userdata=((F - a) / (b - a)).astype(np.float32).ravel()); w.add_geom(name='far_ground', type=mj.mjtGeom.mjGEOM_HFIELD, hfieldname='far_ground', pos=[0, 0, a], rgba=[.40, .40, .38, 1], group=1)
        def style(k): c = COLOUR.get(k, (.35, .36, .36)); return dict(rgba=[*c, *([1] if len(c) == 3 else [])], group=3 if k in self.meta['unseen'] else 1, **(dict(contype=0, conaffinity=0) if k == 'tree_crown' and not crowns else {}))
        skip = {i for i, k in enumerate(kind) if not small and k in SMALL or k == 'tree_crown' and crowns is None or k == 'far_building' and not far}; st = [style(k) for k in kind]; fi = kind.index('far_building'); m = far if area is None else 0
        P, R = A['prim_pos'], np.where(A['prim_type'] == 1, np.maximum(A['prim_size'][:, 0], A['prim_size'][:, 1]), np.linalg.norm(A['prim_size'], axis=1)); e = np.where(A['prim_kind'] == fi, m, 0); lim = lambda x, y, r, e: (x + r > x0 - e) & (x - r < x1 + e) & (y + r > y0 - e) & (y - r < y1 + e)
        for i in np.nonzero(lim(P[:, 0], P[:, 1], R, e) & ~np.isin(A['prim_kind'], list(skip)))[0]: k = A['prim_kind'][i]; w.add_geom(name=f'{kind[k]}_{i}', type=T[A['prim_type'][i]], pos=P[i], quat=A['prim_quat'][i], size=A['prim_size'][i], **st[k])
        for i in range(len(A['cvx_kind'])):
            k = A['cvx_kind'][i]; V = A['cvx_vert'][A['cvx_start'][i]:A['cvx_start'][i + 1]]; a, b = V.min(0), V.max(0); q = m if k == fi else 0
            if k in skip or b[0] < x0 - q or a[0] > x1 + q or b[1] < y0 - q or a[1] > y1 + q: continue
            c = (a + b) / 2; s.add_mesh(name=f'c{i}', uservert=(V - c).ravel()); w.add_geom(name=f'{kind[k]}_c{i}', type=mj.mjtGeom.mjGEOM_MESH, meshname=f'c{i}', pos=c, **st[k])
        return s
    def _kerb_grid(self, X, Y, k):
        out = np.full(X.shape, self.kerb); xs, ys = X[0], Y[:, 0]
        for r in self.a['ramps']:
            i, j = np.searchsorted(xs, [r[0] - 4, r[0] + 4]), np.searchsorted(ys, [r[1] - 4, r[1] + 4])
            if i[0] < i[1] and j[0] < j[1]: q = np.s_[j[0]:j[1], i[0]:i[1]]; out[q] = np.minimum(out[q], self.kerb_height(X[q], Y[q]))
        return out
    @staticmethod
    def kind_of(model, geom):
        """kind of the city object a MuJoCo geom belongs to: 'building', 'car', 'tree_crown', 'city_ground', ..."""
        n = model.geom(geom).name; return n if n in ('city_ground', 'city_water', 'far_ground') else n.rsplit('_', 1)[0]
