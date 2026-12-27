"""Writes a small example replay file with a pavement robot and a drone -> data/demo_paths.json (format: robot/README.md)"""
import json, math, os
import numpy as np
from scene_io import Scene, ROOT
S = Scene(); dt = .1
def smooth(P, n): k = np.ones(n) / n; q = np.pad(P, ((n // 2, n // 2), (0, 0)), 'edge'); return np.stack([np.convolve(q[:, i], k, 'valid') for i in range(P.shape[1])], 1)
def run(way, v): L = np.r_[0, np.cumsum(np.hypot(*np.diff(np.array(way)[:, :2], axis=0).T))]; s = np.arange(0, L[-1], v * dt); return np.stack([np.interp(s, L, np.array(way)[:, i]) for i in range(len(way[0]))], 1)
def quat(yaw, pitch=0., roll=0.): cy, sy, cp, sp, cr, sr = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2), math.cos(roll / 2), math.sin(roll / 2); return [round(v, 4) for v in (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)]
def clear(x, y0, y1):                                     # straight pavement line that keeps the most distance to walls and kerb
    ys = np.arange(y0, y1, 1.); return min((min(S.kerb_dist(x, y), S.wall_dist(x, y) + .3)) for y in ys)
Y0, Y1 = 99, 163; x = max(np.arange(-17, -9, .25), key=lambda x: clear(x, Y0, Y1)); print('pavement line x =', x, 'free width to each side', round(clear(x, Y0, Y1), 2))
P = smooth(run([[x, Y0], [x, Y1]], 1.25), 9); Z = np.array([S.surface(*p) for p in P]); robot = []
for i, (p, z) in enumerate(zip(P, Z)): d = P[min(i + 1, len(P) - 1)] - P[max(i - 1, 0)]; g = Z[min(i + 3, len(P) - 1)] - Z[max(i - 3, 0)]; L = 6 * 1.25 * dt; robot.append(([round(float(v), 3) for v in (*p, z)], quat(math.atan2(d[1], d[0]), -math.atan2(g, L))))
W = [[-58, -20, 5.05], [-58, -20, 9], [-52, -6, 26], [-34, 10, 52], [-6, 22, 80], [30, 32, 104], [60, 40, 118]]; A = np.array(W, float); D = np.r_[0, np.cumsum(np.linalg.norm(np.diff(A, axis=0), axis=1))]; T = np.arange(0, 16, dt); u = T / T[-1]; s = D[-1] * (u * u * (3 - 2 * u)); Q = smooth(np.stack([np.interp(s, D, A[:, i]) for i in range(3)], 1), 31); drone = []
for i, p in enumerate(Q): v = (Q[min(i + 1, len(Q) - 1)] - Q[max(i - 1, 0)]) / (2 * dt); yaw = .55; f = v[0] * math.cos(yaw) + v[1] * math.sin(yaw); drone.append(([round(float(q), 3) for q in p], quat(yaw, min(.35, f * .035))))
json.dump(dict(about='Example paths: a delivery robot on the pavement and a drone', dt=dt, objects=[dict(id='robot1', model='robot', color='#d9d6cc', pos=[r[0] for r in robot], quat=[r[1] for r in robot]), dict(id='drone1', model='drone', color='#d9d6cc', pos=[r[0] for r in drone], quat=[r[1] for r in drone])]), open(os.path.join(ROOT, 'data', 'demo_paths.json'), 'w'), separators=(',', ':')); print(len(robot), len(drone))
