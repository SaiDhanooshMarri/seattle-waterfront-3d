"""Roof heights from the public USGS lidar survey: points of one building outline, relative to the bare-earth elevation model.
Needs tools/fetch_lidar.py once; the plain point file is made here from the cached tiles with tools/laz.mjs."""
import math, os, subprocess
import numpy as np
from geo import ROOT, RAW
class Lidar:
    CELL = 8.
    def __init__(s, frame):
        s.ok = os.path.isdir(os.path.join(RAW, 'lidar')); s.n = 0
        if not s.ok: return
        f = os.path.join(RAW, 'lidar.npy')
        if not os.path.exists(f):
            t = os.path.join(RAW, 'lidar_points.bin'); subprocess.run(['node', os.path.join(ROOT, 'tools', 'laz.mjs'), os.path.join(RAW, 'lidar'), t], check=True)
            a = np.fromfile(t, dtype=[('x', '<f8'), ('y', '<f8'), ('z', '<f8'), ('c', '<i4')]); a = a[(a['c'] & 128) == 0]; R = 6378137.; x, y = frame.to(np.degrees(a['x'] / R), np.degrees(2 * np.arctan(np.exp(a['y'] / R)) - math.pi / 2))
            m = np.maximum(abs(x), abs(y)) < 1300; np.save(f, np.stack([x[m], y[m], a['z'][m], a['c'][m] & 31], 1).astype(np.float32)); del a; os.remove(t)
        w = os.path.join(RAW, 'lidar_wide.npy'); t = frame.a.get('offset')
        if t: p = np.load(w, mmap_mode='r'); p = np.array(p[(abs(p[:, 0] - t[0]) < 420) & (abs(p[:, 1] - t[1]) < 420)]); p[:, 0] -= t[0]; p[:, 1] -= t[1]      # a tile of the larger area
        else: p = np.load(f)
        p = p[~np.isin(p[:, 3], (7, 18))]; s.k = int(2600 / s.CELL) + 2; key = ((p[:, 1] + 1300) // s.CELL).astype(int) * s.k + ((p[:, 0] + 1300) // s.CELL).astype(int); o = np.argsort(key, kind='stable'); s.p = p[o]; s.at = np.searchsorted(key[o], np.arange(s.k * s.k + 1)); s.n = len(p)
    def box(s, lo, hi):
        i0, j0 = [max(0, int((v + 1300) // s.CELL)) for v in lo]; i1, j1 = [min(s.k - 1, int((v + 1300) // s.CELL)) for v in hi]; r = [s.p[s.at[j * s.k + i0]:s.at[j * s.k + i1 + 1]] for j in range(j0, j1 + 1)]; q = np.vstack(r) if r else np.zeros((0, 4)); return q[(q[:, 0] >= lo[0]) & (q[:, 0] <= hi[0]) & (q[:, 1] >= lo[1]) & (q[:, 1] <= hi[1])]
