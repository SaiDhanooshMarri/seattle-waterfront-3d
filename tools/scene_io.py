"""Reads a scene file in Python: ground height, kerb distance, wall distance. Used by the robot export and the demo paths."""
import base64, json, os, sys, zlib
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
def raster(o, kind):
    """a stored raster as rows x columns x channels; filter 'planes': see pack_tiles.py"""
    a = np.frombuffer(zlib.decompress(base64.b64decode(o['data'])), kind)
    if o.get('filter') != 'planes': return a.reshape(o['h'], o['w'], -1)
    return np.moveaxis(np.cumsum(np.cumsum(a.reshape(-1, o['h'], o['w']), 1, dtype=a.dtype), 2, dtype=a.dtype), 0, -1)
class Scene:
    def __init__(s, path=None):
        s.d = json.load(open(path or os.path.join(ROOT, 'data', 'seattle_waterfront.scene.json'), encoding='utf-8')); s.HX, s.HY = s.d['half']; h = s.d['height']; s.H = raster(h, '<u2')[..., 0] * h['scale'] + h['offset']; m = s.d['masks']; s.M = raster(m, 'u1'); s.step = m['step']; s.kerb = s.d['kerb']; s.set_ramps()
    def ground(s, x, y):                                  # the same two triangles per square metre as in the viewer
        u, v = min(max(x + s.HX, 0), s.H.shape[1] - 1.001), min(max(y + s.HY, 0), s.H.shape[0] - 1.001); i, j = int(u), int(v); p, q = u - i, v - j; a, b, c, d = s.H[j, i], s.H[j, i + 1], s.H[j + 1, i], s.H[j + 1, i + 1]; return float(a + (b - a) * p + (d - b) * q if p > q else a + (d - c) * p + (c - a) * q)
    def chan(s, k, x, y):
        u, v = min(max((x + s.HX) / s.step - .5, 0), s.M.shape[1] - 1.001), min(max((y + s.HY) / s.step - .5, 0), s.M.shape[0] - 1.001); i, j = int(u), int(v); p, q = u - i, v - j; D = s.M; return float((D[j, i, k] * (1 - p) + D[j, i + 1, k] * p) * (1 - q) + (D[j + 1, i, k] * (1 - p) + D[j + 1, i + 1, k] * p) * q)
    def kerb_dist(s, x, y): return (s.chan(0, x, y) - 128) * 6 / 127
    def shore_dist(s, x, y): return (s.chan(1, x, y) - 128) * 6 / 127
    def wall_dist(s, x, y): return s.chan(2, x, y) * 8 / 255
    def set_ramps(s):
        s.cells = {}
        for r in s.d.get('ramps', []):
            for i in range(int((r['p'][0] - 4) // 4), int((r['p'][0] + 4) // 4) + 1):
                for j in range(int((r['p'][1] - 4) // 4), int((r['p'][1] + 4) // 4) + 1): s.cells.setdefault((i, j), []).append(r)
    def kerb_at(s, x, y, kd=None):                        # height of the pavement above the street: 15 cm, less on the dropped kerbs of the crossings
        L = s.cells.get((int(x // 4), int(y // 4))); f = 1.
        if L:
            kd = s.kerb_dist(x, y) if kd is None else kd
            for r in L:
                dx, dy = x - r['p'][0], y - r['p'][1]; a = abs(dy * r['n'][0] - dx * r['n'][1])
                if abs(dx * r['n'][0] + dy * r['n'][1]) < 3: f = min(f, max(.06, kd / r['l'], (a - r['w']) / r['f']))
        return s.kerb * f
    def kinds(s, c=1):
        k = s.d['kinds']; D = raster(k, 'u1')[..., c]
        return lambda x, y: D[min(max(int((y + s.HY) / k['step']), 0), k['h'] - 1), min(max(int((x + s.HX) / k['step']), 0), k['w'] - 1)] / 255
    def surface(s, x, y): kd = s.kerb_dist(x, y); return s.ground(x, y) + (s.kerb_at(x, y, kd) if kd > 0 else 0)
