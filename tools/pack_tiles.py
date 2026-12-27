"""Makes the finished tiles smaller without changing a single value: the rasters are stored as differences to the left and lower neighbour, one channel after the other.
python tools/pack_tiles.py [n s ne e se]     Last step of build_tiles.sh.   Concepts used: the prediction filters of the PNG format, planar storage."""
import base64, json, os, sys, zlib
import numpy as np
from scene_io import ROOT, raster
for t in sys.argv[1:] or ['n', 's', 'ne', 'e', 'se']:
    f = os.path.join(ROOT, 'data', f'tile_{t}.scene.json'); before = os.path.getsize(f); d = json.load(open(f, encoding='utf-8'))
    for o, kind in ((d['masks'], 'u1'), (d['kinds'], 'u1'), (d['height'], '<u2'), (d['wide']['height'], '<u2'), (d['wide']['masks'], 'u1')):
        if o.get('filter'): continue
        A = raster(o, kind); P = np.moveaxis(A, -1, 0); D = P.copy(); D[:, :, 1:] -= P[:, :, :-1]; U = D.copy(); U[:, 1:] -= D[:, :-1]
        z = base64.b64encode(zlib.compress(np.ascontiguousarray(U).tobytes(), 9)).decode()
        if len(z) < len(o['data']): o['data'] = z; o['filter'] = 'planes'
        if not np.array_equal(raster(o, kind), A): sys.exit(f'{t}: values changed')
    json.dump(d, open(f, 'w', encoding='utf-8', newline='\n'), separators=(',', ':'), ensure_ascii=False); print(t, round(before / 1e6, 2), '->', round(os.path.getsize(f) / 1e6, 2), 'MB, same values')
