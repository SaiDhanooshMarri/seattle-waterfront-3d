"""Reading the raw data in the local frame. Local frame: metres, origin at the area centre and sea level (NAVD88 zero),
x = across the avenues (uphill), y = along the shore, z = up. The frame is turned by `angle` degrees against east/north."""
import json, math, os
import numpy as np
from PIL import Image
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); RAW = os.path.join(ROOT, 'data', 'raw')

class Frame:
    def __init__(s, a):
        s.a = a; s.o = a.get('offset', [0, 0]); s.t = math.radians(a['angle']); la = math.radians(a['lat'])
        s.ky = 111132.92 - 559.82 * math.cos(2 * la) + 1.175 * math.cos(4 * la); s.kx = 111412.84 * math.cos(la) - 93.5 * math.cos(3 * la)
    def to(s, lon, lat):
        e = (np.asarray(lon) - s.a['lon']) * s.kx; n = (np.asarray(lat) - s.a['lat']) * s.ky; c, k = math.cos(s.t), math.sin(s.t); return c * e + k * n - s.o[0], -k * e + c * n - s.o[1]
    def back(s, x, y):
        c, k = math.cos(s.t), math.sin(s.t); x = x + s.o[0]; y = y + s.o[1]; e = c * x - k * y; n = k * x + c * y; return s.a['lon'] + e / s.kx, s.a['lat'] + n / s.ky

class Dem:
    def __init__(s, frame, name, bounds):                  # the server may return a larger area than asked for: the file knows its real extent
        t = Image.open(os.path.join(RAW, name)); k, p = t.tag_v2.get(33550), t.tag_v2.get(33922); s.f = frame; s.h = np.asarray(t, dtype=np.float64); s.b = (p[4] - t.size[1] * k[1], p[3], p[4], p[3] + t.size[0] * k[0]) if k and p else bounds
    def at(s, x, y):
        lon, lat = s.f.back(np.asarray(x, float), np.asarray(y, float)); return s.ll(lon, lat)
    def ll(s, lon, lat):
        H, W = s.h.shape; b = s.b; u = np.clip((lon - b[1]) / (b[3] - b[1]) * W - .5, 0, W - 1.001); v = np.clip((b[2] - lat) / (b[2] - b[0]) * H - .5, 0, H - 1.001)
        i = u.astype(int); j = v.astype(int); p = u - i; q = v - j; h = s.h
        return (h[j, i] * (1 - p) + h[j, i + 1] * p) * (1 - q) + (h[j + 1, i] * (1 - p) + h[j + 1, i + 1] * p) * q

def load(area):
    a = json.load(open(area)); f = Frame(a); n = a.get('raw', a['name'])                # a tile of the larger area uses the map of the first one
    osm = json.load(open(os.path.join(RAW, n + '_osm.json'), encoding='utf-8'))['elements']
    b = json.load(open(os.path.join(RAW, n + '_bounds.json'))); near = Dem(f, a['name'] + '_dem_near.tif', b['near']); ctx = Dem(f, n + '_dem_ctx.tif', b['ctx'])
    return a, f, osm, near, ctx

def area(p): p = np.asarray(p); x, y = p[:, 0], p[:, 1]; return .5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))
def inside(p, x, y):
    p = np.asarray(p); x = np.asarray(x, float); y = np.asarray(y, float); r = np.zeros(x.shape, bool)
    for (x0, y0), (x1, y1) in zip(p, np.roll(p, -1, 0)):
        if y0 != y1: r ^= ((y0 > y) != (y1 > y)) & (x < (x1 - x0) * (y - y0) / (y1 - y0) + x0)
    return r
