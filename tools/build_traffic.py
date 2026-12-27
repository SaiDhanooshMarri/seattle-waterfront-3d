"""Simulates the street traffic of the scene once and stores it as a replay file -> data/traffic.json (format: robot/README.md).
Cars go straight along their street, keep distance and obey the signals. The signal timing is the one drawn by the viewer:
44 s cycle; streets across the avenues are green for 18 s from t = 0, the avenues from t = 22 s; 3 s yellow, 1 s all red.
Concept used: intelligent driver model (car following)."""
import json, math, os, sys
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); S = json.load(open(sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, 'data', 'seattle_waterfront.scene.json'), encoding='utf-8'))
rng = np.random.default_rng(4); HX, HY = S['half']; END = 132.; DT = .1; KEEP = 2; PRE = 60.; CY = 44.
import base64, zlib
def raster(o, t): return np.frombuffer(zlib.decompress(base64.b64decode(o['data'])), t).reshape(o['h'], o['w']) * o['scale'] + o['offset']
H = raster(S['height'], '<u2'); W = raster(S['wide']['height'], '<u2'); WH = S['wide']['half']
def ground(x, y):
    h, u, v = (H, x + HX, y + HY) if abs(x) < HX and abs(y) < HY else (W, (x + WH) / 10, (y + WH) / 10); i = int(min(max(u, 0), h.shape[1] - 1.001)); j = int(min(max(v, 0), h.shape[0] - 1.001)); p, q = u - i, v - j
    return float((h[j, i] * (1 - p) + h[j, i + 1] * p) * (1 - q) + (h[j + 1, i] * (1 - p) + h[j + 1, i + 1] * p) * q)
segs = [dict(s, pts=np.array(s['pts'], float)) for s in S['streets'] if s['kind'] == 'street']; used = set(); chains = []
for i, s in enumerate(segs):                              # join the pieces of one street that lead straight on
    if i in used: continue
    used.add(i); c = [s['pts']]; info = [s]; go = True
    while go:
        go = False
        for j, o in enumerate(segs):
            if j in used or o['name'] != s['name'] or o['oneway'] != s['oneway']: continue
            a, b = c[0][0], c[-1][-1]; opts = [(o['pts'], 1), (o['pts'][::-1], 1)] if not s['oneway'] else [(o['pts'], 1)]
            for q, _ in opts:
                if np.hypot(*(q[0] - b)) < 1.5: c.append(q); info.append(o); used.add(j); go = True; break
                if np.hypot(*(q[-1] - a)) < 1.5: c.insert(0, q); info.insert(0, o); used.add(j); go = True; break
    p = np.vstack([c[0]] + [q[1:] for q in c[1:]]); own = np.concatenate([[k] * (len(q) - (k > 0)) for k, q in enumerate(c)]); chains.append((p, max(info, key=lambda o: np.hypot(*(o['pts'][-1] - o['pts'][0]))), info, own))
lanes = []; hubs = [np.array(j['p']) for j in S['junctions']]
for p, s, info, own in chains:
    L = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
    if L[-1] < 150: continue
    d = np.arange(0, L[-1], 2.); q = np.stack([np.interp(d, L, p[:, 0]), np.interp(d, L, p[:, 1])], 1); lim = 380; ok = (abs(q) < lim).all(1)
    if ok.sum() < 60: continue
    a, b = np.where(ok)[0][[0, -1]]; q = q[a:b + 1]; k = np.ones(9) / 9; r = np.pad(q, ((4, 4), (0, 0)), 'edge'); q = np.stack([np.convolve(r[:, i], k, 'valid') for i in (0, 1)], 1)
    seg = own[np.minimum(np.searchsorted(L, d, 'left'), len(own) - 1)][a:b + 1]; use = [info[k] for k in seg]; cnt = [o['lanes'] if s['oneway'] else max(1, o['lanes'] // 2) for o in use]; n = int(np.percentile(cnt, 5)); W_ = s['width']   # every stretch has its own width; only lanes that run all the way are driven
    for sg in ((1,) if s['oneway'] else (1, -1)):
        c = q if sg > 0 else q[::-1]; u = np.gradient(c, axis=0); u /= np.hypot(*u.T)[:, None]; right = np.stack([u[:, 1], -u[:, 0]], 1); offs = [np.array([(-o['width'] / 2 + o.get('park', 0) + o.get('lane', 3.2) * (i + .5)) if s['oneway'] else o.get('lane', 3.2) * (i + .5) for o in (use if sg > 0 else use[::-1])]) for i in range(n)]
        for o in offs:
            o = np.convolve(np.pad(o, (6, 6), 'edge'), np.ones(13) / 13, 'valid'); t = c + right * o[:, None]; T = np.r_[0, np.cumsum(np.hypot(*np.diff(t, axis=0).T))]; stops = []
            for h in hubs:
                dd = np.hypot(*(c - h).T); m = int(dd.argmin())
                if dd[m] < 9: v = u[m]; st = min([T[int(np.hypot(*(t - (np.array(z['a']) + z['b']) / 2).T).argmin())] for z in S['stop_lines'] if np.hypot(*((np.array(z['a']) + z['b']) / 2 - h)) < 24 and ((np.array(z['a']) + z['b']) / 2 - h) @ v < -4 and np.hypot(*(t - (np.array(z['a']) + z['b']) / 2).T).min() < 8] + [T[m] - 15.]); stops.append((st - .8, 1 if abs(v[1]) > abs(v[0]) else 0))
            lanes.append(dict(p=t, T=T, stops=sorted(stops), name=s['name'], up=bool(u[len(u) // 2][0] > .8), len=float(T[-1])))
# parked cars that would stand in the way of a lane are taken out of the scene (buses are 2.54 m wide, 0.25 m room on each side)
SIZE = dict(sedan=(4.72, 1.83), hatch=(4.22, 1.79), suv=(4.70, 1.89), van=(5.60, 1.98), pickup=(5.60, 1.97)); free = []; out_ = 0
for q in S['parked']:
    l_, w_ = SIZE[q['k']]; c_, s_ = math.cos(q['r']), math.sin(q['r']); hit = False
    for l in lanes:
        d_ = l['p'] - q['p'][:2]; m_ = np.hypot(*d_.T) < 8
        if m_.any(): u_ = np.abs(d_[m_] @ [c_, s_]); v_ = np.abs(d_[m_] @ [-s_, c_]); hit |= bool(((u_ < l_ / 2 + .3) & (v_ < w_ / 2 + 1.27 + .25)).any())
    if hit: out_ += 1
    else: free.append(q)
S['parked'] = free; print('parked cars removed from lanes', out_, 'left', len(free)); p_ = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, 'data', 'seattle_waterfront.scene.json'); json.dump(S, open(p_, 'w', encoding='utf-8'), separators=(',', ':'), ensure_ascii=False)
json.dump(dict(about='Lanes of the detailed area. pts in metres (scene frame), in driving direction; stops: [distance along the lane of the stop line for the front bumper, signal phase 0 or 1]. Derived from OpenStreetMap, (c) OpenStreetMap contributors, ODbL 1.0.', signal=dict(cycle=CY, green=18, yellow=3, note='phase 0 is green from t = 0, phase 1 from t = 22 s'), lanes=[dict(id=i, street=l['name'], pts=np.round(l['p'], 2).tolist(), stops=[[round(float(a), 2), int(b)] for a, b in l['stops']]) for i, l in enumerate(lanes)]), open(os.path.join(ROOT, 'data', 'lanes.json'), 'w'), separators=(',', ':'))
print(len(chains), 'streets', len(lanes), 'lanes', sum(l['len'] for l in lanes) / 1000, 'km')
def go(ph, t): return (t + CY / 2 * ph) % CY < 18.
def closed(ph, t): return (t + CY / 2 * ph) % CY >= 18.
KIND = ['sedan', 'suv', 'hatch', 'van', 'pickup', 'bus']; LEN = dict(sedan=4.7, suv=4.8, hatch=4.1, van=5.6, pickup=5.5, bus=11.8, ambulance=6); COL = ['#bdc0c3', '#0c0d0f', '#5b5f64', '#dedfdc', '#14284a', '#5c0b0d', '#e6e6e3', '#2d3034', '#08090a', '#a9adb1']
objs = []; ts = np.arange(-PRE, END, DT)
special = max([l for l in lanes if l['up'] and l['len'] > 300] or [None], key=lambda l: len(l['stops']) if l else 0)     # one lane up the hill is kept for the ambulance, which starts with every green
for li, l in enumerate(lanes):
    cars = []; nxt = rng.uniform(0, 5); s0 = 30.
    while l is not special and s0 < l['len'] - 30:                             # start with some cars already there
        if rng.random() < .55: cars.append(None); cars[-1] = dict(s=s0, v=7., k=str(rng.choice(KIND, p=[.33, .33, .17, .08, .06, .03])), c=str(rng.choice(COL)), rec={}, v0=rng.uniform(8.5, 11))
        s0 += rng.uniform(16, 50)
    cars.sort(key=lambda c: -c['s']); done = []
    for n, t in enumerate(ts):
        if l is special:
            if abs((t + .55) % CY - .05) < DT / 2: cars.append(dict(s=0., v=11., k='ambulance', c='#ffffff', rec={}, v0=12.5))
        elif t > nxt and (not cars or cars[-1]['s'] > 16): cars.append(dict(s=0., v=8., k=str(rng.choice(KIND, p=[.33, .33, .17, .08, .06, .03])), c=str(rng.choice(COL)), rec={}, v0=rng.uniform(8.5, 11))); nxt = t + rng.exponential(9.) + 2.5
        lead = None
        for c in cars:
            gap, dv = 1e3, 0.
            if lead: gap = lead['s'] - LEN[lead['k']] / 2 - c['s'] - LEN[c['k']] / 2; dv = c['v'] - lead['v']
            for st, ph in l['stops']:
                g = st - c['s'] - LEN[c['k']] / 2
                if closed(ph, t) and -1. < g < 60 and (c['v'] ** 2 / (2 * 3.2) < g + 1. or g < 2 and c['v'] < 2) and g + 1.8 < gap: gap, dv = g + 1.8, c['v']
            des = 2.2 + max(0., c['v'] * 1.2 + c['v'] * dv / (2 * math.sqrt(1.7 * 2.4))); a = 1.7 * (1 - (c['v'] / c['v0']) ** 4 - (des / max(gap, .3)) ** 2); a = max(-6., min(1.7, a)); c['a'] = a; c['v'] = max(0., c['v'] + a * DT); c['s'] += c['v'] * DT; lead = c
            if t >= -1e-9 and n % KEEP == 0: c['rec'][int(round(t / DT / KEEP))] = (c['s'], a)
        for c in [c for c in cars if c['s'] > l['len'] - 1]: cars.remove(c); done.append(c)
    N = int(round(END / DT / KEEP))
    for c in done + cars:
        if not c['rec']: continue
        pos, yaw, brake = [], [], []
        for i in range(N):
            if i not in c['rec']: pos.append(0); yaw.append(0); brake.append(0); continue
            s, a = c['rec'][i]; e = LEN[c['k']] * .28; f = [np.interp(s + e, l['T'], l['p'][:, k]) for k in (0, 1)]; r = [np.interp(s - e, l['T'], l['p'][:, k]) for k in (0, 1)]; x, y = (f[0] + r[0]) / 2, (f[1] + r[1]) / 2; pos.append([round(x, 2), round(y, 2), round((ground(*f) + ground(*r)) / 2, 2)]); yaw.append(round(math.atan2(f[1] - r[1], f[0] - r[0]), 3)); brake.append(int(a < -.6 or len(brake) and c['rec'].get(i - 1, (0,))[0] == s))
        objs.append(dict(id=f'car{len(objs)}', model=c['k'], color='#c8b13a' if c['k'] == 'bus' else c['c'], lay=1, pos=pos, yaw=yaw, brake=brake))
out = os.path.join(ROOT, 'data', 'traffic.json'); json.dump(dict(about='Traffic simulated for this scene; period %g s. The lanes are derived from OpenStreetMap, (c) OpenStreetMap contributors, ODbL 1.0.' % END, dt=DT * KEEP, objects=objs), open(out, 'w'), separators=(',', ':')); print(len(objs), 'vehicles', round(os.path.getsize(out) / 1e6, 2), 'MB'); print([(l['name'], round(l['len']), l['up'], len(l['stops'])) for l in lanes if l['up']])
