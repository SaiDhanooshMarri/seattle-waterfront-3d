"""Records the street life of the viewer from the traffic model that the robots train with:  python tools/record_street.py quiet|normal|busy [seed] [seconds]
Needs traffic.py and its data/network.npz in vehicles/ (or in the folder named by STREET_MODEL). Writes data/street_LEVEL.json when nothing touched anything while recording.
One ambulance is added: it drives up the hill again and again, keeps its distance and obeys the signals.
File: dt, cars [{id, model, color}], people, n (samples); data = base64(zlib(int16)): for every car x, y (2 cm), yaw (1/5000 rad), flags (1 there, 2 brakes), then for every person x, y, yaw, walked way (2 cm, wraps) + 'there' as yaw != 32767. Each row is stored as differences."""
import hashlib, base64, json, math, os, sys, time, zlib
import numpy as np
sys.dont_write_bytecode = True; ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, os.environ.get('STREET_MODEL', os.path.join(ROOT, 'vehicles')))
import traffic as T
LEVEL = dict(quiet=(25, 110), normal=(60, 260), busy=(105, 460)); level = sys.argv[1]; seed = int(sys.argv[2]) if len(sys.argv) > 2 else 1; REC = float(sys.argv[3]) if len(sys.argv) > 3 else 264.; WARM = 88.; DT = .1; EVERY = 2
W = T.Traffic(1, LEVEL[level], seed); W.reset(0, seed, t0=0.)
# ---- the way of the ambulance: the longest lane up the hill
L = json.load(open(os.path.join(ROOT, 'data', 'lanes.json'), encoding='utf-8')); up = [l for l in L['lanes'] if l['pts'][-1][0] - l['pts'][0][0] > 250]; lane = max(up, key=lambda l: len(l['stops'])); P = np.array(lane['pts'])
# it comes from outside the detailed square, north along the next avenue, and turns right up the hill at the signal, on lanes and stops of the network
av = next(l for l in json.load(open(os.path.join(ROOT, 'data', 'lanes.json'), encoding='utf-8'))['lanes'] if l['pts'][0][1] < -350 and l['pts'][-1][1] > 350 and 30 < l['pts'][0][0] < 60)
A = np.array(av['pts'], float); wayof = lambda Q_: np.r_[0, np.cumsum(np.hypot(*np.diff(Q_, axis=0).T))]; spot = lambda Q_, st: np.array([np.interp(st, wayof(Q_), Q_[:, k]) for k in (0, 1)])
yh = float(np.interp(50, P[:, 0], P[:, 1])); A1 = A[A[:, 1] < yh - 10]; H1 = P[P[:, 0] > A1[-1][0] + 11]; mid = np.array([A1[-1][0], H1[0][1]]); u_ = np.linspace(0, 1, 14)[1:-1, None]
marks = [(spot(A, st), ph) for st, ph in av['stops'] if spot(A, st)[1] < yh - 5] + [(spot(P, st), ph) for st, ph in lane['stops'] if spot(P, st)[0] > H1[0][0]]
P = np.vstack([A1, (1 - u_) ** 2 * A1[-1] + 2 * u_ * (1 - u_) * mid + u_ ** 2 * H1[0], H1]); g_ = np.arange(0, wayof(P)[-1], 1.); P = np.stack([np.interp(g_, wayof(P), P[:, k]) for k in (0, 1)], 1); STOPS = [(float(np.hypot(*(P - m).T).argmin()), ph) for m, ph in marks]; corner = float(np.hypot(*(P - mid).T).argmin())
STOPS.sort(); print('ambulance way', len(P), 'm, stops', STOPS); D = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]; END = D[-1] - 4
at = lambda s: (float(np.interp(s, D, P[:, 0])), float(np.interp(s, D, P[:, 1])))
def pose(s): (a, b), (c, d) = at(s + 1.7), at(s - 1.7); return (a + c) / 2, (b + d) / 2, math.atan2(b - d, a - c)
DEMO = json.load(open(os.path.join(ROOT, 'data', 'demo_paths.json'), encoding='utf-8')); bot = next(o for o in DEMO['objects'] if o['model'] == 'robot'); BT = np.array(bot.get('t') or np.arange(len(bot['pos'])) * DEMO.get('dt', .1)); BP = np.array(bot['pos'])[:, :2]; BY = np.unwrap(bot['yaw'] if 'yaw' in bot else [2 * math.atan2(q[3], q[0]) for q in bot['quat']])
def robot(t): t = min(max(t, 0.), BT[-1]); x, y = (float(np.interp(t, BT, BP[:, i])) for i in (0, 1)); x1, y1 = (float(np.interp(min(t + .2, BT[-1]), BT, BP[:, i])) for i in (0, 1)); return x, y, float(np.interp(t, BT, BY)), math.hypot(x1 - x, y1 - y) / .2, .7, .6, 0, 1   # the pavement robot of the example file, so that people walk round it
amb = None; due = 0.; ext = np.zeros((1, 2, 8)); al, aw = 6.0, 2.1
def drive(t, O):
    global amb, due
    if amb is None:
        if t >= due - 1e-6:                                     # one ride per three signal cycles, as soon as the street is free there
            x, y, _ = pose(2.); amb = [2., 9.5] if not len(O) or np.hypot(O[:, 0] - x, O[:, 1] - y).min() > 9 else None; due = 132. * (t // 132. + 1) if amb else due
        if amb is None: return None
    s, v = amb; gap, dv = 1e3, 0.
    ss = np.arange(s, min(s + 45, D[-1]), .5); bend = 4.2 if corner - 24 < s < corner + 9 else 11.; px = np.interp(ss, D, P[:, 0]); py = np.interp(ss, D, P[:, 1])
    for o in O[np.hypot(O[:, 0] - px[0], O[:, 1] - py[0]) < 55]:
        c, q = math.cos(o[2]), math.sin(o[2]); u = np.abs((px - o[0]) * c + (py - o[1]) * q) - o[4] / 2; w = np.abs(-(px - o[0]) * q + (py - o[1]) * c) - o[5] / 2; hit = np.hypot(np.maximum(u, 0), np.maximum(w, 0)) < aw / 2 + (.75 if o[6] == 3 else .35)
        if hit.any():
            g = ss[hit.argmax()] - s - al / 2
            if g > -al and g < gap: gap = g; dv = v - o[3] * max(0., math.cos(o[2] - pose(s)[2]))
    for st, ph in STOPS:
        g = st - s - al / 2; k = T.light(ph, t)
        if k > 1 and -1 < g < 60 and (v * v / 6.4 < g + 1 or v < 2 and g < 2) and g + 1.8 < gap: gap, dv = g + 1.8, v
    des = 2.4 + max(0., v * 1.3 + v * dv / (2 * math.sqrt(1.7 * 2.6))); a = max(-6.5, min(1.7, 1.7 * (1 - min((v / bend) ** 4, 2.2) - (des / max(gap, .3)) ** 2))); v = max(0., v + a * DT); s += v * DT; amb = [s, v] if s < END else None
    return a
n = int(REC / DT / EVERY); C = np.zeros((n, W.nc + 1, 4)); SIG = np.zeros((n, W.nc, 4)); Q = np.zeros((n, W.np, 4)); way = np.zeros(W.np); last = None; t0 = time.time(); touch = []; ident = np.zeros(W.nc, int); before = None; v_amb = []
for k in range(int((WARM + REC) / DT)):
    t = round(k * DT, 3); a = drive(t, W.objects(0))
    if amb: x, y, h = pose(amb[0]); ext[0, 0] = x, y, h, amb[1], al, aw, 0, 0
    else: ext[0, 0] = 9e4, 9e4, 0, 0, al, aw, 0, 0
    ext[0, 1] = robot(t - WARM)
    if t >= WARM - 1e-6 and (j := round((t - WARM) / DT)) % EVERY == 0 and j // EVERY < n:
        j //= EVERY; c, q = W.C[0], W.Q[0]; on = c[:, T.ON] > 0; C[j, :-1] = np.c_[c[:, [T.X, T.Y, T.YAW]], on + 2 * (on & ((c[:, T.ACC] < -.6) | (c[:, T.V] < .2)))]; C[j, -1] = (*ext[0, 0, :3], (1 + 2 * (a is not None and (a < -.6 or amb[1] < .2))) if amb else 0)
        SIG[j] = c[:, [T.L, T.W, T.TYPE, T.COLOR]]
        xy = q[:, [T.PX, T.PY]]; pon = q[:, T.PON] > 0; step = np.hypot(*(xy - last).T) if last is not None else way * 0; way += np.where(step < 1.2, step, 0); last = xy.copy(); Q[j] = np.c_[xy, q[:, T.PYAW], pon]; Q[j, :, 3] = np.where(pon, way, -1)
        if amb and j * EVERY * DT < 16: v_amb.append(amb[1])
        O = W.objects(0); rb = ext[0, 1]; dd = np.hypot(O[:, 0] - rb[0], O[:, 1] - rb[1]); touch += [(round(t - WARM, 1), 'robot', int(o[6])) for o in O[(dd < .55) & (O[:, 6] == 3)]]
        if amb:                                                # the ambulance against everything
            O = W.objects(0); near = O[np.hypot(O[:, 0] - x, O[:, 1] - y) < 14]
            for o in near:
                if T.rect_gap(x, y, h, al, aw, o[0], o[1], o[2], o[4], o[5]) <= 0: touch.append((round(t - WARM, 1), 'ambulance', int(o[6])))
    if k == int(WARM / DT): before = W.counts(0)
    W.step(ext)
    if k % 600 == 0: print(f'{t:.0f} s, {time.time() - t0:.0f} s of work', flush=True)
now = W.counts(0); d = {k: round(now[k] - before[k], 2) for k in now if k != 'moving_share'}; print(json.dumps(d), 'ambulance and robot touches', len(touch), touch[:3], 'speed in the first 16 s', round(float(np.mean(v_amb or [0])), 1))
np.savez_compressed(os.path.join(ROOT, 'data', 'raw', f'street_{level}_{seed}.npz'), C=C, Q=Q, L=W.C[0][:, [T.L, T.W, T.TYPE, T.COLOR]])
bad = d['car_car'] + d['car_person'] + d['red_light'] + len(touch); print('clean' if not bad else f'NOT CLEAN: {bad}')
if bad and '--force' not in sys.argv: sys.exit(1)
COL = ['#bdc0c3', '#0c0d0f', '#5b5f64', '#dedfdc', '#14284a', '#5c0b0d', '#e6e6e3', '#2d3034', '#08090a', '#a9adb1']; far = lambda A: np.abs(A[..., 0]) > 620
C[..., 3][far(C)] = 0; Q[..., 3][far(Q)] = -1
# A place in the model is used again by a new car after one has left, so every ride is taken apart; rides of the same kind of car then share a track.
rides = []; tracks = []
for i in range(W.nc):
    on = C[:, i, 3] > 0; new = on.copy(); new[1:] &= ~on[:-1] | (np.abs(SIG[1:, i] - SIG[:-1, i]).max(1) > 1e-9) | (np.hypot(*(C[1:, i, :2] - C[:-1, i, :2]).T) > 6)
    for a in np.flatnonzero(new):
        b = a + 1
        while b < n and on[b] and not new[b]: b += 1
        l_, w_, ty, col = SIG[a, i]; rides.append((a, b, i, 'bus' if ty == 2 else 'van' if ty == 1 else 'hatch' if l_ < 4.4 else 'suv' if w_ > 1.86 else 'sedan', col))
for a, b, i, m, col in sorted(rides):
    k = next((k for k in tracks if k['m'] == m and k['end'] < a), None)
    if k is None: k = dict(m=m, col=col, C=np.zeros((n, 4))); tracks.append(k)
    k['C'][a:b] = C[a:b, i]; k['end'] = b
cars = [dict(id=f'car{i}', model=k['m'], color='#c8b13a' if k['m'] == 'bus' else COL[int(k['col'] * 9.999)]) for i, k in enumerate(tracks)] + [dict(id='ambulance', model='ambulance', color='#ffffff')]; TR = [k['C'] for k in tracks] + [C[:, -1]]; print(len(rides), 'rides in', len(tracks), 'tracks')
# people step aside at once in the model; a real person takes about a second for it
def calm(A, w): e = np.pad(A, ((w, w), (0, 0)), mode='reflect', reflect_type='odd'); g = np.exp(-.5 * (np.arange(-w, w + 1) / (w / 2.2)) ** 2); return np.stack([np.convolve(e[:, k], g / g.sum(), 'valid') for k in range(A.shape[1])], 1)
for i in range(W.np):
    on = Q[:, i, 3] >= 0; cut = np.flatnonzero(np.r_[True, (on[1:] != on[:-1]) | (np.hypot(*np.diff(Q[:, i, :2], axis=0).T) > 2), True])
    for a, b in zip(cut[:-1], cut[1:]):
        if on[a] and b - a > 12: Q[a:b, i, :2] = calm(Q[a:b, i, :2], 5); Q[a:b, i, 2:3] = calm(np.unwrap(Q[a:b, i, 2])[:, None], 3); Q[a:b, i, 3] = Q[a, i, 3] + np.r_[0, np.cumsum(np.hypot(*np.diff(Q[a:b, i, :2], axis=0).T))]
rows = []
for A in TR: on = A[:, 3] > 0; rows += [np.where(on, A[:, 0] * 50, 0), np.where(on, A[:, 1] * 50, 0), np.where(on, (A[:, 2] + math.pi) % (2 * math.pi) * 5000 - 5000 * math.pi, 0), A[:, 3]]
for i in range(W.np): on = Q[:, i, 3] >= 0; rows += [np.where(on, Q[:, i, 0] * 50, 0), np.where(on, Q[:, i, 1] * 50, 0), np.where(on, (Q[:, i, 2] + math.pi) % (2 * math.pi) * 5000 - 5000 * math.pi, 32767), np.maximum(Q[:, i, 3], 0) * 50]
R = np.round(np.array(rows)).astype(np.int64); R = ((R + 32768) % 65536 - 32768).astype(np.int16); Z = zlib.compress(np.diff(R, axis=1, prepend=np.zeros((len(R), 1), np.int16)).astype('<i2').tobytes(), 9)
p = os.path.join(ROOT, 'data', f'street_{level}.json'); json.dump(dict(about='Cars and people recorded from the traffic model of this project. Ways derived from OpenStreetMap, (c) OpenStreetMap contributors, ODbL 1.0.', level=level, model_sha256=hashlib.sha256(open(os.path.join(ROOT, 'vehicles', 'traffic.py'), 'rb').read()).hexdigest(), dt=DT * EVERY, n=n, people=W.np, cars=cars, data=base64.b64encode(Z).decode()), open(p, 'w', encoding='utf-8')); print(p, round(os.path.getsize(p) / 1e6, 2), 'MB')
