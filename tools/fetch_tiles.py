"""Extra raw data for the tiles of the larger area (data/tiles/*.area.json), fetched once into data/raw: 1 m ground heights of every tile and the
finest lidar level around all tiles. Sources: U.S. Geological Survey, 3D Elevation Program (public domain). Run again until it says "complete"."""
import glob, json, math, os, subprocess, sys, time
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, os.path.join(ROOT, 'tools')); sys.argv = sys.argv[:1] + ['list'] + sys.argv[1:]
from geo import Frame, RAW
import fetch, fetch_lidar as F
from concurrent.futures import ThreadPoolExecutor
A = F.A; f = Frame(A); boxes = []
for p in sorted(glob.glob(os.path.join(ROOT, 'data', 'tiles', '*.area.json'))):
    a = json.load(open(p)); lon, lat = Frame(a).back(0., 0.); fetch.dem(a['name'] + '_dem_near.tif', fetch.box(dict(lat=float(lat), lon=float(lon)), 520), (1000, 1000)); o, h = a['offset'], a['half']; boxes.append((o[0] - h[0] - 40, o[1] - h[1] - 40, o[0] + h[0] + 40, o[1] + h[1] + 40))
def frame_of(mx, my): return f.to(np.degrees(np.asarray(mx) / F.R), np.degrees(2 * np.arctan(np.exp(np.asarray(my) / F.R)) - math.pi / 2))
def fine(k):
    d, x, y, z = map(int, k.split('-')); s = F.W / 2 ** d; X, Y = frame_of([F.b[0] + (x + i) * s for i in (0, 1, 0, 1)], [F.b[1] + (y + j) * s for j in (0, 0, 1, 1)]); return any(X.max() > a and X.min() < c and Y.max() > b and Y.min() < e for a, b, c, e in boxes)
H = F.H; todo = [k for k, v in H.items() if v == -1 and int(k.split('-')[0]) <= F.DEPTH and fine(k)]
while todo: k = todo.pop(); h = json.load(open(F.get(f'ept-hierarchy/{k}.json'))); todo += [q for q, v in h.items() if v == -1 and q != k and fine(q) and int(q.split('-')[0]) <= F.DEPTH]; H.update(h)
N = [k for k, v in H.items() if v > 0 and int(k.split('-')[0]) == F.DEPTH and fine(k)]; left = [k for k in N if not os.path.exists(os.path.join(F.OUT, f'ept-data_{k}.laz'))]; print('finest tiles', len(N), 'points', sum(H[k] for k in N), 'still to fetch', len(left)); t0 = time.time()
with ThreadPoolExecutor(3) as ex: list(ex.map(lambda k: F.get(f'ept-data/{k}.laz') if time.time() - t0 < 100 else None, left))
left = [k for k in left if not os.path.exists(os.path.join(F.OUT, f'ept-data_{k}.laz'))]; print('left', len(left))
if not left:
    w = os.path.join(RAW, 'lidar_wide.npy')
    if not os.path.exists(w):
        t = os.path.join(RAW, 'lidar_points.bin'); subprocess.run(['node', os.path.join(ROOT, 'tools', 'laz.mjs'), F.OUT, t], check=True); a = np.memmap(t, dtype=[('x', '<f8'), ('y', '<f8'), ('z', '<f8'), ('c', '<i4')], mode='r'); out = []
        for i in range(0, len(a), 2000000):
            q = np.array(a[i:i + 2000000]); q = q[(q['c'] & 128) == 0]; x, y = frame_of(q['x'], q['y']); m = (abs(x) < 1000) & (abs(y) < 1000); out.append(np.stack([x[m], y[m], q['z'][m], q['c'][m] & 31], 1).astype(np.float32))
        np.save(w, np.concatenate(out)); del a; os.remove(t)
    print('complete', np.load(w, mmap_mode='r').shape)
