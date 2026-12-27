"""Looks through everything that would be published and stops at the first class of trouble:  python tools/release_check.py [--copy FOLDER]
Every file must be named in SOURCES.md; no real business or building names (needs data/raw), no personal paths, addresses or keys, no leftover roof data of the city,
no missing credits, no file over 25 MB, 60 MB in all. If all is well it writes the exact list of files to release_files.txt. Compressed fields inside the data files and text inside pictures are looked at too."""
import base64, fnmatch, io, json, os, re, shutil, sys, zipfile, zlib
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); os.chdir(os.environ.get('RELEASE_ROOT', ROOT)); rd = lambda p: open(p, 'rb').read(); bad = []
SHIP = ['index.html', 'README.md', 'SOURCES.md', 'THIRD_PARTY_NOTICES.md', 'tools/film.sh', 'LICENSE', '.gitignore', 'Open Seattle.bat', 'js/*.js', 'js/fx/*.js', 'assets/*', 'vendor/three/*', 'data/*.json', 'data/*.npz', 'data/LICENSE.md', 'robot/*.py', 'robot/README.md', 'test/*.mjs', 'tools/*.py', 'tools/*.mjs', 'tools/build_all.sh', 'tools/build_tiles.sh', 'data/tiles/*.json', 'test/street_check.py', 'screenshots/*.jpg', 'release_files.txt', '.nojekyll']
KEEP_OUT = ('data/raw/', 'data/traffic.json', '_not_for_release/', 'drone/', 'vehicles/', 'videos/', '__pycache__', 'screenshots/v', 'screenshots/round', '.lock', '_release_test')
def ship():
    out = []
    for d, _, F in os.walk('.'):
        for f in F:
            p = os.path.relpath(os.path.join(d, f), '.').replace(os.sep, '/')
            if any(k in p for k in KEEP_OUT): continue
            if any(fnmatch.fnmatchcase(p, s) and (s.count('/') == p.count('/') or s.startswith('vendor')) for s in SHIP): out.append(p)
    return sorted(out)
files = ship(); total = sum(map(os.path.getsize, files)); fail = lambda what, where: bad.append(f'{what}: {where}')
# 1 sizes and sources
for p in files:
    if os.path.getsize(p) > 25e6: fail('over 25 MB', p)
if total > 60e6: fail('over 60 MB in all', round(total / 1e6, 1))
src = rd('SOURCES.md').decode('utf-8'); listed = [q.split(' ')[0] if not q.startswith('Open ') else q for q in re.findall(r'`([^`]+)`', src)]
for p in files:
    if not any(fnmatch.fnmatchcase(p, q) for q in listed): fail('not in SOURCES.md', p)
for q in listed:
    if q.startswith('assets/') and '.' in q and not any(fnmatch.fnmatchcase(p, q) for p in files): fail('SOURCES.md names a missing file', q)
# 2 all text, also from compressed fields, archives and pictures
def strings(b, n=5): return '\n'.join(m.decode('latin-1') for m in re.findall(rb'[\x20-\x7e]{%d,}' % n, b) if re.search(rb'[A-Za-z]{4}', m))
def unpack(o, out):
    if isinstance(o, dict): [unpack(v, out) for v in o.values()]
    elif isinstance(o, list): [unpack(v, out) for v in o if isinstance(v, (dict, list, str))]
    elif isinstance(o, str) and len(o) > 200 and re.fullmatch(r'[A-Za-z0-9+/=\s]+', o):
        r = base64.b64decode(o + '=' * (-len(o) % 4))
        try: r = zlib.decompress(r)
        except zlib.error: pass                                # a plain packed field, not a compressed one
        out.append(strings(r, 12))
def cut(o):                                                    # the same JSON without its packed fields
    if isinstance(o, dict): return {k: cut(v) for k, v in o.items()}
    if isinstance(o, list): return [cut(v) for v in o] if any(isinstance(v, (dict, list, str)) for v in o) else []
    return '' if isinstance(o, str) and len(o) > 200 and re.fullmatch(r'[A-Za-z0-9+/=\s]+', o) else o
text = {}
for p in files:
    b = rd(p); x = p.rsplit('.', 1)[-1].lower()
    if x == 'json': o = json.loads(b.decode('utf-8')); more = []; unpack(o, more); text[p] = json.dumps(cut(o), ensure_ascii=False) + '\n' + '\n'.join(more)
    elif x == 'npz':
        import numpy as np
        z = np.load(io.BytesIO(b), allow_pickle=False); text[p] = '\n'.join(str(z[k]) if z[k].dtype.kind in 'US' else strings(z[k].tobytes(), 12) for k in z.files) + '\n'.join(zipfile.ZipFile(io.BytesIO(b)).namelist())
    elif x in ('jpg', 'jpeg', 'png', 'webp'):
        from PIL import Image
        i = Image.open(io.BytesIO(b)); info = {k: v for k, v in i.info.items() if k not in ('jfif', 'jfif_version', 'jfif_unit', 'jfif_density', 'icc_profile')}; text[p] = str(info) if info else ''
        if info: fail('picture carries extra data', f'{p} {list(info)}')
    elif x == 'bin': text[p] = strings(b, 12)
    else: text[p] = b.decode('utf-8')
own = {p: t for p, t in text.items() if not p.startswith('vendor/')}; me = 'tools/release_check.py'
RULES = {'personal path': r'[A-Za-z]:[\\/]+(Users|learn|home)\b|/(home|Users)/[a-z]|AppData|OneDrive', 'e-mail address': r'(?<![\w.+-])[\w.+-]{1,64}@[\w-]{1,64}\.(com|org|net|edu|io|gov)\b',
         'key or password': r'(?i)\b(api[_-]?key|secret|passw(or)?d|access[_-]?token|bearer|client[_-]?secret)\b\s*[:=]\s*[\'"]?\w|AKIA[0-9A-Z]{16}|gh[pousr]_\w{20,}|sk-[\w-]{20,}|AIza[\w-]{30,}|-----BEGIN|eyJ[\w-]{20,}\.',
         'roof data of the city': r'(?i)data-seattlecitygis|seattle\.gov|seattlecitygis|BP_ELEV|building.outline.*city of seattle'}
for p, t in text.items():
    for name, r in RULES.items():
        if p == me: continue
        for m in re.finditer(r, t):
            if name == 'e-mail address' and p.startswith('vendor/'): continue
            fail(name, f'{p}: {t[max(0, m.start() - 15):m.end() + 25]!r}'); break
for q in ['data/seattle_waterfront.scene.json'] + [p for p in files if fnmatch.fnmatchcase(p, 'data/tile_*.scene.json')]:
  S = json.loads(rd(q).decode('utf-8')); kinds = {b['src'] for b in S['buildings']}
  if kinds - {'lidar', 'map height', 'map levels', 'estimate'}: fail('roof data from an unknown source', f'{q} {kinds}')
  if any('name' in b for b in S['buildings']) or any('name' in t for t in S['things']): fail('names on houses or things', q)
  if 'OpenStreetMap' not in text[q]: fail('missing notice', f'OpenStreetMap in {q}')
# 3 real names from the map
raw = ROOT.replace(os.sep, '/') + '/data/raw/seattle_waterfront_osm.json'; hits = {}
if os.path.exists(raw):
    names = set()
    for e in json.load(open(raw, encoding='utf-8'))['elements']:
        t = e.get('tags', {})
        for k in ('name', 'brand', 'operator', 'old_name', 'alt_name', 'official_name', 'artist_name'):
            if k in t and not ('highway' in t and k == 'name'): names.add(t[k].strip())
    plain = {l.strip().lower() for l in '''apartments parking office offices market records shoes flowers coffee books garage hotel street marina building tower asia arcadia avenue one bolero harbor station park plaza pier the city washington seattle elliott bay
        google amazon.com openstreetmap contributors bicycle repair apex summit focus union level north south east west base boundary limit relay signal echo origin planet circle local public target express studio staple sound balance normal nitro press bond core via fig bike ferry stairs bench'''.split()}
    ok = {'United States', 'Seattle', 'Washington', 'Elliott Bay', 'Puget Sound', 'City of Seattle', 'Waterfront', 'Parking', 'Office'}
    blob = {p: (t, t.lower()) for p, t in own.items() if p != me}
    for n in names:
        if len(n) < 4 or n in ok or n.lower() in plain or re.fullmatch(r'[\d\W]+|\d+(st|nd|rd|th).*(Street|Avenue)', n): continue
        r = re.compile(r'(?<![\w])' + re.escape(n) + r'(?![\w])', 0 if ' ' not in n else re.I)
        for p, (t, low) in blob.items():
            if n in t or ' ' in n and n.lower() in low:
                if r.search(t): hits.setdefault(n, []).append(p)
    for n, P in hits.items(): fail('real name from the map', f'{n!r} in {P[:3]}')
else: print('note: data/raw is not here, so names were not compared with the map')
BRANDS = r'\b(Starbucks|Toyota|Honda|Ford|Tesla|BMW|Mercedes|Chevrolet|Subaru|Nissan|Hyundai|Volkswagen|Audi|Jeep|Lexus|Mazda|Volvo|Medic One|AMR|Boeing|Microsoft|Nordstrom|Space Needle|Great Wheel|Pike Place)\b'
for p, t in own.items():
    if p not in (me, 'test/browser.mjs') and (m := re.search(BRANDS, t)): fail('brand or landmark', f'{p}: {m.group(0)}')
# 4 notices
need = {'index.html': ['OpenStreetMap contributors', 'openstreetmap.org/copyright'], 'README.md': ['OpenStreetMap contributors', 'not affiliated with or endorsed by', 'navigation', 'as is', 'open an issue', 'ODbL', 'CC0', 'MIT'], 'LICENSE': ['MIT License', 'Sai Dhanoosh Marri', 'WITHOUT WARRANTY'],
        'data/LICENSE.md': ['Open Database License', 'opendatacommons.org/licenses/odbl', 'OpenStreetMap contributors'], 'vendor/three/LICENSE': ['MIT', 'three.js authors'], 'tools/stills.mjs': ['© OpenStreetMap contributors'], 'tools/record.mjs': ['OpenStreetMap contributors'], 'tools/clip.mjs': ['© OpenStreetMap contributors'], 'robot/README.md': ['Open Database License']}
for p, W in need.items():
    for w in W:
        if w not in text.get(p, ''): fail('missing notice', f'{w!r} in {p}')
for p in ('data/seattle_waterfront.scene.json', 'data/lanes.json', 'data/street_quiet.json', 'data/street_normal.json', 'data/street_busy.json', 'data/horizon.json', 'data/demo_paths.json', 'data/seattle_v1.solid.npz'):
    if p in text and p not in ('data/horizon.json', 'data/demo_paths.json') and 'OpenStreetMap' not in text[p]: fail('missing notice', f'OpenStreetMap in {p}')
# 5 the viewer must run from any plain web server and load nothing from elsewhere
for p, t in own.items():
    if p.endswith(('.js', '.html')):
        for m in re.finditer(r'''(?:src|href)\s*=\s*["'](/|https?:)[^"']*|(?:import|fetch|from)\s*\(?\s*["'`](/|https?:)[^"'`]*''', t):
            if 'openstreetmap.org/copyright' not in m.group(0): fail('not a relative path', f'{p}: {m.group(0)}')
print(f'{len(files)} files, {total / 1e6:.1f} MB, largest {max(files, key=os.path.getsize)}')
if not bad: open('release_files.txt', 'w', encoding='utf-8', newline='\n').write('\n'.join(sorted({*files, 'release_files.txt'})) + '\n')
if bad: print('\n'.join(bad[:60])); print(len(bad), 'problems'); sys.exit(1)
print('release check passed')
if '--copy' in sys.argv:
    to = sys.argv[sys.argv.index('--copy') + 1]
    for p in files: os.makedirs(os.path.dirname(os.path.join(to, p)) or to, exist_ok=True); shutil.copyfile(p, os.path.join(to, p))
    print('copied to', to)
