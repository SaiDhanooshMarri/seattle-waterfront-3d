"""Keeps geometry v1 unchanged.   python tools/freeze.py make | check
make   writes data/seattle_v1.frozen.json with a checksum of every array in the solid file (only once)
check  1. the solid file still has these checksums  2. a newly built candidate (node tools/export_solid.mjs, tools/build_solid.py) has the same solids in the same places"""
import hashlib, json, os, sys
import numpy as np
R = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); F, M, C = (os.path.join(R, 'data', *p) for p in (('seattle_v1.solid.npz',), ('seattle_v1.frozen.json',), ('raw', 'candidate.solid.npz')))
def sums(f): return {k: hashlib.sha256(f[k].tobytes() + str((f[k].dtype, f[k].shape)).encode()).hexdigest() for k in sorted(f.files)}
f = np.load(F)
if sys.argv[1:] == ['make']:
    if os.path.exists(M): sys.exit('already frozen')
    json.dump(dict(name='seattle_v1', frozen='2026-12-26', rule='Positions and sizes of solid things do not change any more. A larger area is a new version and contains this one unchanged.', sha256=sums(f)), open(M, 'w'), indent=1); print('frozen', len(f.files), 'arrays'); sys.exit()
want = json.load(open(M))['sha256']; bad = [k for k, v in sums(f).items() if want.get(k) != v]; print('solid file', 'CHANGED: ' + ', '.join(bad) if bad else 'unchanged')
if os.path.exists(C):
    g = np.load(C)
    for k in f.files:
        if k == 'meta': continue
        a, b = f[k], g[k]
        if a.shape != b.shape: bad.append(k); print(k, 'other size', a.shape, b.shape); continue
        e = float(np.abs(a.astype(np.float64) - b).max()) if a.size else 0; tol = .002 if a.dtype.kind == 'f' else 0
        if k == 'prim_quat': e = float((1 - np.abs((a.astype(float) * b).sum(1))).max())
        if e > tol: bad.append(k); print(k, 'differs by up to', e)
    print('candidate built from the viewer', 'DIFFERS' if bad else 'has the same solids')
sys.exit(1 if bad else 0)
