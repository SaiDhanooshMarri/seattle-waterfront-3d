"""Last step for the scene file: dropped kerbs at the crossings, and kind and size of every street tree.
Both are part of the solid world (geometry v1): viewer and robot export read them from the scene file."""
import json, math, os, sys, hashlib
import numpy as np
from scene_io import Scene, ROOT
p_ = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, 'data', 'seattle_waterfront.scene.json'); S = Scene(p_); d = S.d; d['ramps'] = []
def h(*a): return int(hashlib.sha256(repr(a).encode()).hexdigest()[:12], 16) / 16 ** 12      # a fixed random number for a place
# ramps: where a crossing meets the kerb. p on the kerb line, n into the pavement, w half width of the level part, l length, f width of each flare
WAY = dict(w=.9, l=1.5, f=1.2); ramps = []
for c in d['crossings']:
    a, b = np.array(c['a'], float), np.array(c['b'], float); u = (b - a) / max(np.hypot(*(b - a)), 1e-6)
    for e, n in ((a, -u), (b, u)):
        for s in np.arange(-2.5, 3.5, .05):
            q = e + n * s
            if S.kerb_dist(*q) > 0: break
        else: continue
        if (np.abs(q) > np.array([S.HX, S.HY]) - 4).any() or S.kerb_dist(*(q + n * 1.4)) < .7 or S.shore_dist(*q) < 2 or S.wall_dist(*(q + n * 1.2)) < .4: continue
        g = np.array([S.kerb_dist(q[0] + .5, q[1]) - S.kerb_dist(q[0] - .5, q[1]), S.kerb_dist(q[0], q[1] + .5) - S.kerb_dist(q[0], q[1] - .5)]); g /= max(np.hypot(*g), 1e-6)
        if g @ n < .5 or any(np.hypot(*(q - r)) < 2.4 for r, _ in ramps): continue
        ramps.append((q, g))
d['ramps'] = [dict(p=[round(float(v), 2) for v in q], n=[round(float(v), 3) for v in g], **WAY) for q, g in ramps]; S.set_ramps()
def in_ramp(x, y, m=.35): return any(abs((x - r['p'][0]) * -r['n'][1] + (y - r['p'][1]) * r['n'][0]) < r['w'] + m and -.5 < (x - r['p'][0]) * r['n'][0] + (y - r['p'][1]) * r['n'][1] < r['l'] + .6 for r in d['ramps'])
n0 = len(d['things']); lost = [t['t'] for t in d['things'] if in_ramp(*t['p'][:2])]
for t in d['things']:                                     # poles are moved to the edge of the ramp, everything else is left out
    if in_ramp(*t['p'][:2]) and t['t'] in ('signal', 'lamp'):
        r = min(d['ramps'], key=lambda r: np.hypot(t['p'][0] - r['p'][0], t['p'][1] - r['p'][1])); tx, ty = -r['n'][1], r['n'][0]; a = (t['p'][0] - r['p'][0]) * tx + (t['p'][1] - r['p'][1]) * ty; k = math.copysign(r['w'] + r['f'] + .25, a) - a; t['p'][0] = round(t['p'][0] + tx * k, 2); t['p'][1] = round(t['p'][1] + ty * k, 2)
d['things'] = [t for t in d['things'] if not in_ramp(*t['p'][:2])]
# trees: kind by stretch of street, size by kind and by the room there is. h height, r crown radius, b height of the lowest leaves, t trunk radius
KIND = dict(maple=(8, 12, .37, .27), plane=(10, 14, .34, .28), linden=(8, 11.5, .29, .25), conifer=(9, 15, .19, .14)); T = [t for t in d['things'] if t['t'] == 'tree']; P = np.array([t['p'][:2] for t in T]); K = d['kinds']; bed = S.kinds()
for i, t in enumerate(T):
    x, y = P[i]; wd = S.wall_dist(x, y); nn = np.sort(np.hypot(*(P - P[i]).T))[1]; q = h('street', math.floor(x / 75), math.floor((y + .3 * x) / 90)); s = 'maple' if q < .38 else 'plane' if q < .66 else 'linden'
    if h('one', round(x, 1), round(y, 1)) < .12: s = ('maple', 'plane', 'linden')[int(h('other', x, y) * 3)]
    if bed(x, y) > .5 and wd > 4 and h('con', x, y) < .30: s = 'conifer'
    lo, hi, kr, kb = KIND[s]; H = lo + (hi - lo) * h('size', x, y); r = kr * H * (.92 + .16 * h('wide', x, y)); r = min(r, max(1.5, (wd - .35) if wd < 7.9 else 9), max(1.7, .8 * nn)); H = min(H, max(5.5, r * (5.6 if s == 'conifer' else 4.2))); b = max(kb * H, 1.6 if s == 'conifer' else 2.5)
    kd = S.kerb_dist(x, y)                                # over the street the leaves start higher, so that buses and ambulances pass below
    if kd < r + .3:
        if s == 'conifer': r = max(1.2, min(r, kd))
        else: b = max(b, 3.4); H = max(H, b + 3.2)
    t.update(sp=s, h=round(H, 2), r2=round(r, 2), b=round(b, 2), tr=round(.012 * H + .035, 3))
json.dump(d, open(p_ + '.part', 'w', encoding='utf-8'), separators=(',', ':'), ensure_ascii=False); os.replace(p_ + '.part', p_)
from collections import Counter
print('ramps', len(ramps), 'things in the way', Counter(lost), n0, '->', len(d['things']), 'trees', Counter(t['sp'] for t in T), 'height', np.percentile([t['h'] for t in T], [0, 50, 100]), 'crown', np.percentile([t['r2'] for t in T], [0, 50, 100]))
