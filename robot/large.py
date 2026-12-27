"""The larger area (geometry v2, 900 x 1800 m) for robots: the frozen first square plus five tiles around it.
The first square is the file seattle_v1.solid.npz itself, so everything trained there stays valid.   Format of the files: README.md"""
import json, os
import numpy as np
from city import City, FILE
DATA = os.path.dirname(FILE); TILES = ('n', 's', 'ne', 'e', 'se')


class LargeCity:
    """Same questions as City, answered by the part under each point. Without lanes and traffic outside the first square."""
    def __init__(self, tiles=TILES):
        self.first = City(); self.parts = [(self.first, np.zeros(2))]
        for t in tiles: c = City(os.path.join(DATA, f'seattle_large_{t}.solid.npz')); self.parts.append((c, np.array(c.meta['offset'], float)))
        self.kinds, self.labels, self.water = self.first.kinds, self.first.labels, self.first.water; b = [(o - c.half, o + c.half) for c, o in self.parts]; self.lo, self.hi = np.min([v[0] for v in b], 0), np.max([v[1] for v in b], 0)

    def _ask(self, name, x, y, dtype=float):
        x, y = np.broadcast_arrays(np.asarray(x, float), np.asarray(y, float)); out = np.zeros(x.shape, dtype); left = np.ones(x.shape, bool)
        for c, o in self.parts:
            m = left & (np.abs(x - o[0]) <= c.half[0]) & (np.abs(y - o[1]) <= c.half[1])
            if m.any(): out[m] = getattr(c, name)(x[m] - o[0], y[m] - o[1]); left &= ~m
        if left.any(): out[left] = getattr(self.first, name)(x[left], y[left])
        return out
    def ground(self, x, y): return self._ask('ground', x, y)
    def surface(self, x, y): return self._ask('surface', x, y)
    def kerb_dist(self, x, y): return self._ask('kerb_dist', x, y)
    def shore_dist(self, x, y): return self._ask('shore_dist', x, y)
    def label(self, x, y): return self._ask('label', x, y, int)

    def solids(self):
        """all simple solids in one frame: type, kind, position, quaternion, half sizes; and the convex pieces as [(kind, corners)]"""
        A = [(c.a, np.array([*o, 0.])) for c, o in self.parts]; far = self.kinds.index('far_building'); keep = [~((a['prim_kind'] == far) & self._covered(a['prim_pos'][:, :2] - a['prim_size'][:, :2], a['prim_pos'][:, :2] + a['prim_size'][:, :2])) if i == 0 else np.ones(len(a['prim_kind']), bool) for i, (a, o) in enumerate(A)]
        prim = dict(type=np.concatenate([a['prim_type'][k] for (a, _), k in zip(A, keep)]), kind=np.concatenate([a['prim_kind'][k] for (a, _), k in zip(A, keep)]), pos=np.concatenate([a['prim_pos'][k] + o for (a, o), k in zip(A, keep)]), quat=np.concatenate([a['prim_quat'][k] for (a, _), k in zip(A, keep)]), size=np.concatenate([a['prim_size'][k] for (a, _), k in zip(A, keep)])); cvx = []
        for i, (a, o) in enumerate(A):
            for j, k in enumerate(a['cvx_kind']):
                V = a['cvx_vert'][a['cvx_start'][j]:a['cvx_start'][j + 1]] + o
                if i == 0 and k == far and self._covered(V.min(0)[None, :2], V.max(0)[None, :2])[0]: continue      # the first file has plain blocks where the tiles have houses
                cvx.append((int(k), V))
        return prim, cvx
    def _covered(self, lo, hi):
        """does the box reach into one of the tiles? The viewer uses the same rule"""
        return np.any([((hi > o - c.half) & (lo < o + c.half)).all(1) for c, o in self.parts[1:]], 0) if len(self.parts) > 1 else np.zeros(len(lo), bool)
