"""Download the coarse levels of the public USGS lidar survey for one area, once, into data/raw/lidar (cached).
Source: USGS 3D Elevation Program, project WA_KingCo_1_2021, public domain, as Entwine point tiles on the USGS open data bucket.
Usage: python tools/fetch_lidar.py [list]     "list" only shows how much would be fetched"""
import json, math, os, sys, time, urllib.request
from concurrent.futures import ThreadPoolExecutor
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); OUT = os.path.join(ROOT, 'data', 'raw', 'lidar'); os.makedirs(OUT, exist_ok=True)
A = json.load(open(os.path.join(ROOT, 'data', 'area.json'))); BASE = 'https://usgs-lidar-public.s3.us-west-2.amazonaws.com/' + A.get('lidar', 'WA_KingCo_1_2021') + '/'; UA = {'User-Agent': 'city-world-scene-builder/1.0'}
def get(name):
    p = os.path.join(OUT, name.replace('/', '_'))
    if not os.path.exists(p):
        for k in range(4):
            try:
                with urllib.request.urlopen(urllib.request.Request(BASE + name, headers=UA), timeout=60) as r: b = r.read()
                break
            except Exception as e: print('retry', name, e); time.sleep(5)
        else: raise SystemExit('could not fetch ' + name)
        open(p + '.part', 'wb').write(b); os.replace(p + '.part', p)
    return p
E_ = json.load(open(get('ept.json'))); R = 6378137.
def merc(lat, lon): return math.radians(lon) * R, math.log(math.tan(math.pi / 4 + math.radians(lat) / 2)) * R
half = A['context'] / math.cos(math.radians(A['lat'])); cx, cy = merc(A['lat'], A['lon']); b = E_['bounds']; W = b[3] - b[0]
DEPTH = int(A.get('lidar_depth', 9));
def hit(k):                                               # the finest level only around the detailed area
    d, x, y, z = map(int, k.split('-')); s = W / 2 ** d; h = half if d < DEPTH else A.get('lidar_near', 480) / math.cos(math.radians(A['lat'])); return b[0] + x * s < cx + h and b[0] + (x + 1) * s > cx - h and b[1] + y * s < cy + h and b[1] + (y + 1) * s > cy - h
H = json.load(open(get('ept-hierarchy/0-0-0-0.json'))); todo = [k for k, v in H.items() if v == -1 and hit(k) and int(k.split('-')[0]) <= DEPTH]
while todo: k = todo.pop(); h = json.load(open(get(f'ept-hierarchy/{k}.json'))); todo += [q for q, v in h.items() if v == -1 and q != k and hit(q) and int(q.split('-')[0]) <= DEPTH]; H.update(h)
N = sorted(k for k, v in H.items() if v > 0 and hit(k) and int(k.split('-')[0]) <= DEPTH); by = {}
for k in N: d = int(k.split('-')[0]); by.setdefault(d, [0, 0]); by[d][0] += 1; by[d][1] += H[k]
print('tiles', len(N), 'points', sum(H[k] for k in N), {d: tuple(v) for d, v in by.items()})
json.dump({k: H[k] for k in N}, open(os.path.join(OUT, 'tiles.json'), 'w'))
if 'list' not in sys.argv:
    t0 = time.time(); left = [k for k in N if not os.path.exists(os.path.join(OUT, f'ept-data_{k}.laz'))]
    with ThreadPoolExecutor(4) as ex:
        for i, _ in enumerate(ex.map(lambda k: get(f'ept-data/{k}.laz') if time.time() - t0 < 80 else None, left)): pass
    n = sum(os.path.exists(os.path.join(OUT, f'ept-data_{k}.laz')) for k in N); print('have', n, 'of', len(N), 'tiles', '' if n == len(N) else '- run again to continue')
