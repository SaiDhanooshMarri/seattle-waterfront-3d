"""Draws our own brick walls at the size of US modular brick (194 x 57 mm + 10 mm joint): 12 bricks x 36 courses = 2.438 m square, tiling.
Writes wall_0 (red common), wall_1 (smooth buff), wall_2 (dark, iron-spotted) as _c colour, _n normal x/y + roughness, _h height."""
import json, os
import numpy as np
from PIL import Image
OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'assets'); N = 1024; SIZE = 2.4384; PX = SIZE / N
def noise(r, cells, oct=4):
    a = np.zeros((N, N)); amp = 1.
    for o in range(oct):
        c = min(cells * 2 ** o, N); g = r.random((c, c)); t = np.arange(N) * c / N; i = t.astype(int); f = t - i; f = f * f * (3 - 2 * f); j = (i + 1) % c; A = g[np.ix_(i, i)] * (1 - f)[None] + g[np.ix_(i, j)] * f[None]; B = g[np.ix_(j, i)] * (1 - f)[None] + g[np.ix_(j, j)] * f[None]; a += amp * (A * (1 - f)[:, None] + B * f[:, None]); amp *= .5
    return (a - a.mean()) / a.std()
srgb = lambda c: np.where(c <= .0031308, c * 12.92, 1.055 * np.clip(c, 0, 1) ** (1 / 2.4) - .055)
def brick(seed, cols, mortar, wob, spots, header, smooth):
    r = np.random.default_rng(seed); y, x = np.mgrid[0:N, 0:N] * PX; ch, bl = SIZE / 36, SIZE / 12; e1, e2 = noise(r, 60), noise(r, 60); xx, yy = x + e1 * wob, y + e2 * wob * .8; row = np.floor(yy / ch).astype(int) % 36; hd = header & (row % 6 == 5); L = np.where(hd, bl / 2, bl); sh = np.where(row % 2, bl / 2, 0) + np.where(hd, bl / 4, 0); u = (xx + sh) / L; k = np.floor(u).astype(int); k = np.where(hd, k % 24, k % 12); fx = (u - np.floor(u)) * L; fy = yy - np.floor(yy / ch) * ch; tone = r.random((36, 24)); pick = r.random((36, 24)); tilt = r.normal(0, 1, (36, 24, 2)); size = r.normal(0, .0009, (36, 24)); d = np.minimum(np.minimum(fx, L - fx), np.minimum(fy, ch - fy)) - .005 - np.abs(size[row, k]); m = np.clip(d / .0028 + .5, 0, 1); m = m * m * (3 - 2 * m)
    fine, mid = noise(r, 200, 3), noise(r, 24, 4); C = np.array(cols); idx = np.minimum((pick[row, k] ** 1.25 * len(C)).astype(int), len(C) - 1); c = C[idx] * (.82 + .36 * tone[row, k])[..., None] * (1 + .10 * mid + .07 * fine)[..., None]
    if spots: c *= (1 - .55 * (noise(r, 160, 2) > 1.55))[..., None]
    drag = noise(np.random.default_rng(seed + 5), 90, 2); mo = np.array(mortar) * (1 + .10 * fine + .12 * mid)[..., None]; col = c * m[..., None] + mo * (1 - m)[..., None]; face = tilt[row, k, 0] * (fx / L - .5) * .0012 + tilt[row, k, 1] * (fy / ch - .5) * .0009; h = m * (.0052 + face + (0 if smooth else .00035 * drag)) + .00022 * fine; gx = (np.roll(h, -1, 1) - np.roll(h, 1, 1)) / (2 * PX); gy = (np.roll(h, -1, 0) - np.roll(h, 1, 0)) / (2 * PX); s = .55; n = np.stack([-gx * s, gy * s, np.ones_like(gx)], -1); n /= np.linalg.norm(n, axis=-1, keepdims=True); rough = np.where(m > .5, .70 if smooth else .84, .93) + .03 * fine
    return np.clip(col, 0, 1), n, np.clip(rough, 0, 1), np.clip(h / .007, 0, 1)
SET = [(11, [[.30, .098, .055], [.34, .125, .070], [.25, .078, .048], [.38, .155, .088], [.19, .062, .045]], [.36, .33, .29], .0007, 0, True, 0), (12, [[.44, .33, .205], [.48, .37, .24], [.40, .29, .175], [.52, .41, .28]], [.42, .38, .32], .0003, 1, False, 1), (13, [[.115, .055, .042], [.145, .068, .050], [.085, .046, .040], [.17, .085, .058], [.070, .045, .044]], [.20, .185, .165], .0003, 1, False, 1)]
def run():
    p = os.path.join(OUT, 'materials.json'); meta = json.load(open(p, encoding='utf-8'))
    for i, a in enumerate(SET):
        c, n, r, h = brick(*a); u8 = lambda v: (np.clip(v, 0, 1) * 255 + .5).astype(np.uint8); Image.fromarray(u8(srgb(c))).save(f'{OUT}/wall_{i}_c.jpg', quality=92, subsampling=0); Image.fromarray(u8(np.stack([n[..., 0] * .5 + .5, n[..., 1] * .5 + .5, r], -1))).save(f'{OUT}/wall_{i}_n.jpg', quality=93, subsampling=0); Image.fromarray(u8(np.stack([h, h * 0 + 1, h * 0], -1))).save(f'{OUT}/wall_{i}_h.jpg', quality=90); meta['wall'][i] = dict(name='own brick ' + 'red buff dark'.split()[i], size=SIZE, mean=[round(float(v), 4) for v in c.mean((0, 1))])
    meta['credits'] = [q for q in meta['credits'] if not q[0].startswith('brick_wall')]; json.dump(meta, open(p, 'w', encoding='utf-8'))
if __name__ == '__main__': run()
