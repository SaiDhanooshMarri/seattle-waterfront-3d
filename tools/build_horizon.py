"""Far shores and mountains: samples the coarse USGS heights on a fan of rays around the area -> data/horizon.json"""
import base64, sys
from geo import *
a = json.load(open(sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, 'data', 'area.json'))); f = Frame(a); b = a['horizon']; d = Dem(f, a['name'] + '_dem_horizon.tif', b); AZ = 900; r = np.geomspace(1350, 88000, 110); az = np.arange(AZ) / AZ * 2 * math.pi
x = np.cos(az)[:, None] * r; y = np.sin(az)[:, None] * r; lon, lat = f.back(x, y); inside_ = (lon > b[1]) & (lon < b[3]) & (lat > b[0]) & (lat < b[2]); h = np.where(inside_, d.ll(np.clip(lon, b[1], b[3]), np.clip(lat, b[0], b[2])), 40.); h = np.where(np.isfinite(h) & (h > -50), h, 0); near = inside_ & (h < 2.5); h = np.where(near, -30, h); k = np.minimum(1, (r - 1350) / 500); h = np.where(h > 0, h * (.6 + .4 * k), h)
json.dump(dict(about='Heights in decimetres on rays around the origin. Source: U.S. Geological Survey, 3DEP (public domain).', az=AZ, r=[round(float(v), 1) for v in r], data=base64.b64encode(np.round(h * 10).astype('<i2').tobytes()).decode()), open(os.path.join(ROOT, 'data', 'horizon.json'), 'w')); print('max height', h.max())
