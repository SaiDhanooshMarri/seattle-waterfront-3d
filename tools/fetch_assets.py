"""Download CC0 pictures and models from Poly Haven once (cache: data/raw/polyhaven) and pack them small into assets/.
wall_*.jpg / ground_*.jpg: _c colour, _n = normal x, normal y, roughness; _h = height, ambient occlusion (ground only).
Models become .bin: uint32 vertex count, uint32 index count, positions f32, normals f32, uv f32, indices u32."""
import json, os, struct, urllib.request
import numpy as np
from PIL import Image
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); CACHE = os.path.join(ROOT, 'data', 'raw', 'polyhaven'); OUT = os.path.join(ROOT, 'assets'); os.makedirs(CACHE, exist_ok=True)
GROUND = ['asphalt_02', 'concrete_floor_worn_001', 'rectangular_paving', 'square_cobblestone', 'wood_planks_grey', 'brown_mud_leaves_01']
WALL = ['brick_wall_006', 'brick_wall_11', 'brick_wall_10', 'granite_tile_03', 'concrete_wall_006', 'white_stucco', 'box_profile_metal_sheet', 'weathered_plank_siding', 'rock_wall_08', 'gravel_concrete_03']
MODEL = ['covered_car', 'outdoor_table_chair_set_01', 'exterior_aircon_unit', 'planter_box_02']
def get(url, name):
    p = os.path.join(CACHE, name)
    if not os.path.exists(p):
        with urllib.request.urlopen(urllib.request.Request(url, headers={'User-Agent': 'city-world-scene-builder/1.0'}), timeout=90) as r: b = r.read()
        open(p + '.part', 'wb').write(b); os.replace(p + '.part', p)
    return p
files = lambda a: json.load(open(get('https://api.polyhaven.com/files/' + a, a + '.files.json')))
info = lambda a: json.load(open(get('https://api.polyhaven.com/info/' + a, a + '.info.json'), encoding='utf-8'))
def img(f, a, keys):
    for k in f:
        if k.lower() in keys: return Image.open(get(f[k]['1k']['jpg']['url'], f'{a}_{keys[0]}.jpg'))
    return None
lin = lambda c: np.where(c <= .04045, c / 12.92, ((c + .055) / 1.055) ** 2.4)
meta = dict(ground=[], wall=[], credits=[])
for kind, L in (('ground', GROUND), ('wall', WALL)):
    for i, a in enumerate(L):
        f = files(a); n = info(a); c = img(f, a, ['diffuse', 'diff', 'col']).convert('RGB'); no = img(f, a, ['nor_gl']).convert('RGB'); ro = img(f, a, ['rough', 'roughness']); ao = img(f, a, ['ao']); hi = img(f, a, ['displacement', 'disp'])
        g = lambda m, d: np.asarray((m or Image.new('L', c.size, d)).convert('L').resize((1024, 1024)), np.float32)
        h = np.asarray(hi, np.float32) if hi else np.zeros((1024, 1024)); h = h if h.ndim == 2 else h[..., 0]; lo, up = np.percentile(h, [.5, 99.5]); h = np.clip((h - lo) / max(1e-3, up - lo), 0, 1) * 255
        c.resize((1024, 1024)).save(f'{OUT}/{kind}_{i}_c.jpg', quality=88, subsampling=0); N = np.asarray(no.resize((1024, 1024)), np.float32)
        Image.fromarray(np.stack([N[..., 0], N[..., 1], g(ro, 180)], -1).astype(np.uint8)).save(f'{OUT}/{kind}_{i}_n.jpg', quality=90, subsampling=0)
        Image.fromarray(np.stack([h, g(ao, 255), h * 0], -1).astype(np.uint8)).save(f'{OUT}/{kind}_{i}_h.jpg', quality=88, subsampling=0)
        meta[kind].append(dict(name=a, size=round(n.get('dimensions', [2000])[0] / 1000, 2), mean=[round(float(v), 4) for v in lin(np.asarray(c, np.float32) / 255).mean((0, 1))])); meta['credits'].append([a, ', '.join(n['authors'])])
def model(a):
    f = files(a)['gltf']['1k']['gltf']; g = json.load(open(get(f['url'], a + '.gltf'))); inc = f['include']; B = [open(get(inc[b['uri']]['url'], a + '_' + os.path.basename(b['uri'])), 'rb').read() for b in g['buffers']]
    def acc(i):
        A = g['accessors'][i]; v = g['bufferViews'][A['bufferView']]; ty = {5126: '<f4', 5125: '<u4', 5123: '<u2', 5121: 'u1'}[A['componentType']]; n = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}[A['type']]
        return np.frombuffer(B[v['buffer']], ty, A['count'] * n, v.get('byteOffset', 0) + A.get('byteOffset', 0)).reshape(-1, n)
    P, N, U, I, base = [], [], [], [], 0
    def quat(q): x, y, z, w = q; return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    for nd in g['nodes']:
        if 'mesh' not in nd: continue
        R = quat(nd.get('rotation', [0, 0, 0, 1])); s = np.array(nd.get('scale', [1, 1, 1])); t = np.array(nd.get('translation', [0, 0, 0]))
        for pr in g['meshes'][nd['mesh']]['primitives']: at = pr['attributes']; p = acc(at['POSITION']); P.append((p * s) @ R.T + t); N.append(acc(at['NORMAL']) @ R.T); U.append(acc(at['TEXCOORD_0'])); I.append(acc(pr['indices']).ravel().astype(np.uint32) + base); base += len(p)
    P, N, U, I = np.vstack(P), np.vstack(N), np.vstack(U), np.concatenate(I)
    open(f'{OUT}/{a}.bin', 'wb').write(struct.pack('<II', len(P), len(I)) + P.astype('<f4').tobytes() + N.astype('<f4').tobytes() + U.astype('<f4').tobytes() + I.astype('<u4').tobytes())
    im = [k for k in inc if k.lower().endswith('.jpg') or k.lower().endswith('.png')]; d = [k for k in im if 'diff' in k.lower()][0]; Image.open(get(inc[d]['url'], a + '_' + os.path.basename(d))).convert('RGB').resize((512, 512)).save(f'{OUT}/{a}_c.jpg', quality=86)
    print(a, len(P), len(I) // 3, P.min(0).round(2), P.max(0).round(2), len(g['nodes'])); meta['credits'].append([a, ', '.join(info(a)['authors'])])
for a in MODEL: model(a)
json.dump(meta, open(OUT + '/materials.json', 'w'), indent=1); print([(m['name'], m['size'], m['mean']) for m in meta['ground'] + meta['wall']])
